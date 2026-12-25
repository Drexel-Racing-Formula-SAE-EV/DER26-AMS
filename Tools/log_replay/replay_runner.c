/*
 * replay_runner.c
 * Author: Mahad Faisal* (2026)
 *
 * Runs the real estimator task on a PC, 60S wheels-up configuration.
 * replay.py feeds it from a CAN log. Only the RTOS calls are replaced: the
 * task's wait for the next measurement reads the next line of stdin instead.
 *   I ms amps valid calibrated range    one 50 Hz current sample
 *   E ms sequence 4 x (15 mV, 24 dC)    one cell scan, 0 / -32768 = unusable
 *   B                                   the AMS restarted
 */
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app/app.h"
#include "app/tasks/estimator_task.h"
#include "drivers/current_sensor.h"
#include "logic/current/ams_fuse_heat.h"
#include "logic/current/ams_fuse_observer.h"
#include "logic/faults/ams_safety.h"

#if AMS_ESTIMATOR_VOLTAGE_SOURCE != AMS_ESTIMATOR_VOLTAGE_SOURCE_RAW
#error "The log carries only raw cell voltages"
#endif
#define TEMP_UNUSABLE (-32768)

void estimator_task_fn(void *argument);

static app_data_t app;
static ams_current_window_t window;
static uint32_t now;
static uint32_t sequence;
static double initial_soc = -1.0;
static bool booted;
static bool stepped;
static jmp_buf restart;
/* Both fuse models, side by side. The limits come from the log's current. */
static ams_sop_config_t sop_cfg;
static ams_fuse_observer_config_t fuse_cfg;
static ams_fuse_observer_t fuse;
static ams_fuse_observer_result_t fuse_out;
static ams_fuse_heat_t fuse_heat;
static uint32_t fuse_tick;

uint32_t osKernelGetTickCount(void) { return now; }
void vPortEnterCritical(void) {}
void vPortExitCritical(void) {}
void vTaskDelete(TaskHandle_t task) { (void)task; }
uint32_t ams_safety_reset_flags(void) { return 0u; }
/* Linked in, never reached: cell_scan() passes no accumulator. */
uint8_t accumulator_configured_smb_count(const accumulator_t *acc) { (void)acc; return 0u; }
void ams_heartbeat_kick(app_data_t *data, ams_heartbeat_id_t id, uint32_t tick)
{
    (void)data; (void)id; (void)tick;
}
TaskHandle_t xTaskCreateStatic(TaskFunction_t fn, const char *const name, const uint32_t depth,
                               void *const arg, UBaseType_t prio, StackType_t *const stack,
                               StaticTask_t *const tcb)
{
    (void)fn; (void)name; (void)depth; (void)arg; (void)prio; (void)stack; (void)tcb;
    return NULL;
}

static void bad_input(void)
{
    (void)fprintf(stderr, "replay_runner: bad input\n");
    exit(2);
}

static long next_number(char **p)
{
    char *end;
    const long value = strtol(*p, &end, 10);
    if(end == *p)
    {
        bad_input();
    }
    *p = end;
    return value;
}

static void current_sample(const char *line)
{
    unsigned long tick;
    double amps;
    unsigned valid, calibrated, range;
    if(sscanf(line, "I %lu %lf %u %u %u", &tick, &amps, &valid, &calibrated, &range) != 5)
    {
        bad_input();
    }
    now = (uint32_t)tick;
    /* The log says whether the calibration was confident, not its numbers. */
    uint16_t uncertainty_mA = UINT16_MAX;
    if(calibrated && (range == CURRENT_SENSOR_RANGE_50A))
    {
        uncertainty_mA = AMS_DHAB_CAL_UNCERTAINTY_50A_MA;
    }
    else if(calibrated && (range == CURRENT_SENSOR_RANGE_800A))
    {
        uncertainty_mA = AMS_DHAB_CAL_UNCERTAINTY_800A_MA;
    }
    ams_current_window_set_sensor_metadata(&app.current_window, uncertainty_mA, (uint8_t)range);
    ams_current_window_update(&app.current_window, now, (float)amps, (float)amps,
                              valid != 0u, calibrated != 0u, calibrated ? AMS_DHAB_CAL_ID : 0u);
}

static void start_fuse_models(void)
{
    ams_sop_default_config(&sop_cfg);
    ams_fuse_observer_default_config(&fuse_cfg);
    (void)ams_fuse_observer_init_conservative(&fuse, &fuse_cfg);
    memset(&fuse_out, 0, sizeof(fuse_out));
    memset(&fuse_heat, 0, sizeof(fuse_heat));
    fuse_tick = now;
}

static void step_fuse_models(const ams_measurement_snapshot_t *m)
{
    int16_t hottest = TEMP_UNUSABLE;
    for(unsigned seg = 0u; seg < NSMBS; seg++)
    {
        for(unsigned t = 0u; t < NTEMPS; t++)
        {
            hottest = (m->temp_deci_c[seg][t] > hottest) ? m->temp_deci_c[seg][t] : hottest;
        }
    }
    const bool current_ok = window.valid && window.calibration_record_confident &&
                            (window.uncertainty_mA != UINT16_MAX);
    const bool temperature_ok = hottest != TEMP_UNUSABLE;
    const float uncertainty_a = (float)window.uncertainty_mA / 1000.0f;
    const ams_fuse_observer_input_t old_input = {
        .pack_current_a = window.average_A, .current_uncertainty_a = uncertainty_a,
        .temperature_proxy_c = (float)hottest / 10.0f, .elapsed_s = (float)(now - fuse_tick) / 1000.0f,
        .measurement_valid = current_ok && temperature_ok, .current_calibrated = 1u,
        .current_polarity_validated = 1u, .model_validated = 1u };
    (void)ams_fuse_observer_update(&fuse, &fuse_cfg, &sop_cfg, &old_input, &fuse_out);
    fuse_tick = now;
    const ams_fuse_heat_input_t input = {
        .rms_a = window.rms_A, .uncertainty_a = uncertainty_a,
        .hottest_cell_c = (float)hottest / 10.0f, .tick_ms = now,
        .current_valid = current_ok, .temperature_valid = temperature_ok };
    ams_fuse_heat_update(&fuse_heat, &sop_cfg, &input);
}

/* The end of a scan in adbms_task.c: close the current window at the voltage
 * boundary and publish both together. */
static void cell_scan(char *line)
{
    char *p = line + 1;
    now = (uint32_t)next_number(&p);
    sequence = (uint32_t)next_number(&p);
    (void)ams_current_window_rotate(&app.current_window, now, &window);

    app.measurement_store.next_sequence = sequence - 1u;
    ams_measurement_snapshot_t *m = ams_measurement_store_begin_write(&app.measurement_store);
    if(m == NULL)
    {
        bad_input();
    }
    ams_measurement_snapshot_prepare(m, NULL, &window, now, now, now, NULL, 0u,
        AMS_MEAS_BALANCE_RECOVERED | (window.valid ? AMS_MEAS_VALID_CURRENT : 0u));
    for(unsigned seg = 0u; seg < NSMBS; seg++)
    {
        for(unsigned cell = 0u; cell < NCELLS; cell++)
        {
            m->cell_mv[seg][cell] = (uint16_t)next_number(&p);
            m->cell_usable_mask[seg] |= (uint16_t)((m->cell_mv[seg][cell] != 0u) << cell);
        }
        for(unsigned t = 0u; t < NTEMPS; t++)
        {
            m->temp_deci_c[seg][t] = (int16_t)next_number(&p);
            m->temp_usable_mask[seg] |= (uint32_t)(m->temp_deci_c[seg][t] != TEMP_UNUSABLE) << t;
        }
    }
    step_fuse_models(m);
    (void)ams_measurement_store_publish(&app.measurement_store, m);
}

static void write_header(void)
{
    printf("time_ms,measurement_seq,interval_A,sample_A,current_valid,pack_soc_pct,cc_soc_pct");
    for(unsigned s = 1u; s <= NSMBS; s++)
    {
        printf(",s%u_soc_pct,s%u_core_C,s%u_r0_mohm,s%u_innovation_mV,s%u_valid,s%u_acquired,s%u_faults",
               s, s, s, s, s, s, s);
    }
    printf(",fuse_now_pct,fuse_now_1s_A,fuse_new_pct,fuse_new_1s_A");
    printf("\n");
}

static void write_row(void)
{
    const ams_estimator_t *est = &app.estimator;
    printf("%lu,%lu,%.3f,%.3f,%d,%.3f,%.3f", (unsigned long)now, (unsigned long)sequence,
           (double)window.average_A, (double)window.latest_A, (int)window.valid,
           (double)est->pack_soc * 100.0, (double)est->cc_soc * 100.0);
    for(unsigned s = 0u; s < NSMBS; s++)
    {
        const ams_ekf_instance_t *e = &est->inst[s];
        printf(",%.3f,%.2f,%.3f,%.1f,%u,%d,0x%lX", (double)e->soc * 100.0, (double)e->t_core_C,
               (double)e->r0_ohm * 1000.0, (double)e->innovation_V * 1000.0, (unsigned)e->valid,
               (int)ams_ekf_acquisition_complete(e), (unsigned long)e->fault_flags);
    }
    printf(",%.1f,%.1f,%.1f,%.1f", (double)fuse.thermal_utilization * 100.0,
           (double)fuse_out.discharge_current_cap_a[1], (double)fuse_heat.heat * 100.0,
           (double)fuse_heat.discharge_limit_a[1]);
    printf("\n");
}

/* The log began after start-up: skip acquisition. Trust the given SoC to about
 * 0.5 %, and let the first voltages settle the unknown polarization. */
static void apply_initial_soc(void)
{
    ams_estimator_cc_reset(&app.estimator, (float)initial_soc);
    for(unsigned s = 0u; s < NSMBS; s++)
    {
        ams_ekf_instance_t *e = &app.estimator.inst[s];
        e->soc = (float)initial_soc;
        e->p_soc = 0.005f * 0.005f;
        e->p_vp1 = AMS_EKF_ACQ_VP1_SIGMA_INIT_V * AMS_EKF_ACQ_VP1_SIGMA_INIT_V;
        e->p_vp2 = AMS_EKF_ACQ_VP2_SIGMA_INIT_V * AMS_EKF_ACQ_VP2_SIGMA_INIT_V;
        e->acquisition.state = AMS_EKF_ACQ_COMPLETE;
    }
}

TickType_t xTaskGetTickCount(void) { return osKernelGetTickCount(); }
void task_wait_count(TickType_t *last, TickType_t period) { (void)last; (void)period; }
uint32_t ulTaskGenericNotifyTake(UBaseType_t index, BaseType_t clear, TickType_t ticks)
{ (void)index;
    static char line[2048];
    (void)clear; (void)ticks;
    if(stepped)
    {
        write_row();
    }
    else if(!booted && (initial_soc >= 0.0))
    {
        apply_initial_soc();
    }
    booted = true;
    while(fgets(line, sizeof(line), stdin) != NULL)
    {
        if(line[0] == 'I')
        {
            current_sample(line);
        }
        else if(line[0] == 'E')
        {
            cell_scan(line);
            stepped = true;
            return 1u;
        }
        else
        {
            longjmp(restart, 1);
        }
    }
    exit(0);
}

int main(int argc, char **argv)
{
    if(argc > 1)
    {
        initial_soc = strtod(argv[1], NULL);
    }
    write_header();
    (void)setjmp(restart);
    memset(&app, 0, sizeof(app));
    stepped = false;
    app.state = STATE_DISCARGE;
    ams_measurement_store_init(&app.measurement_store);
    ams_current_window_init(&app.current_window, now);
    start_fuse_models();
    estimator_task_fn(&app);
    return 1;
}
