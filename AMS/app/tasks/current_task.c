#include "drivers/task_wait.h"
/*
 * currentt_task.c
 *
 *  Created on: Apr 15, 2024
 *      Author: Mahad Faisal* (current implementation, 2026)
 *      First version by: Justin Nguyen
 */

#include "app/tasks/current_task.h"
#include "drivers/chip_supply.h"
#include "drivers/current_stream.h"
#include "logic/current/fault_snapshot.h"
#include "shared/can/ams_ecu_messages.h"

#include <math.h>

#define CURRENT_TASK_PERIOD_MS (1000u / CURRENT_FREQ)

void current_task_fn(void *argument);

static StaticTask_t current_task_tcb;
static StackType_t current_task_stack[AMS_STACK_CURRENT_WORDS];
static TaskHandle_t current_task_handle = NULL;

static uint32_t current_task_abs_deciamps(float current_a)
{
    double scaled;

    if(!isfinite(current_a) || (current_a <= 0.0f))
    {
        return 0u;
    }

    scaled = (double)current_a * 10.0;
    if(scaled >= (double)UINT32_MAX)
    {
        return UINT32_MAX;
    }

    return (uint32_t)(scaled + 0.5);
}

static uint16_t current_task_selected_uncertainty_mA(
    const current_sensor_t *sensor)
{
    if((sensor == NULL) || !current_sensor_calibration_confident(sensor))
    {
        return UINT16_MAX;
    }

    switch(sensor->selected_range)
    {
    case CURRENT_SENSOR_RANGE_50A:
        return sensor->calibration_uncertainty_50a_mA;
    case CURRENT_SENSOR_RANGE_800A:
        return sensor->calibration_uncertainty_800a_mA;
    case CURRENT_SENSOR_RANGE_UNKNOWN:
    default:
        return UINT16_MAX;
    }
}

/* AMS_TEST_RELAXED: the current windows use the last good sample for this long
 * instead of a bad one. */
#define CURRENT_HELD_SAMPLE_MS 60u
/* Two samples closer than this are averaged, a real step is not. */
#define CURRENT_STEADY_A       8.0f

/* One sample as the current windows take it. */
typedef struct
{
    float current_a;
    float filtered_a;
    uint32_t calibration_id;
    uint32_t tick;
    uint16_t uncertainty_mA;
    uint8_t range;
    bool calibrated;
    bool valid;
} current_window_sample_t;

static current_fault_mode_t current_task_fault_mode_from_state(state_t state)
{
    switch(state)
    {
        case STATE_START:
            /* STATE_START is software initialization, not control of the
             * hardware precharge circuit.  The conservative precharge limits
             * are retained here only to detect unexpected pack current while
             * BMS_OK and the shutdown loop should still be open. */
            return CURRENT_FAULT_MODE_PRECHARGE;
        case STATE_CHARGE:
            return CURRENT_FAULT_MODE_CHARGE;
        case STATE_DISCARGE:
            return CURRENT_FAULT_MODE_DRIVE;
        case STATE_BALANCE:
        case STATE_NULL:
        case STATE_ERROR:
        default:
            return CURRENT_FAULT_MODE_IDLE;
    }
}

static void current_task_publish_fault_state(app_data_t *app_data,
                                             const current_fault_state_t *fault,
                                             const current_sensor_t *sensor,
                                             float published_current,
                                             uint32_t sample_tick)
{
    if((app_data == NULL) || (fault == NULL) || (sensor == NULL))
    {
        return;
    }

    /* The caller owns the current-data mutex across sensor conversion, fault
     * evaluation, and this interval update. This keeps service calibration
     * from changing offsets or references halfway through a sample. */
    bool calibration_record_confident =
        current_sensor_calibration_confident(sensor);
    uint32_t calibration_id = calibration_record_confident ?
                              sensor->calibration_id : 0u;
    current_window_sample_t in = {
        .current_a = published_current,
        .filtered_a = sensor->current_filtered,
        .calibration_id = calibration_id,
        .uncertainty_mA = current_task_selected_uncertainty_mA(sensor),
        .range = (uint8_t)sensor->selected_range,
        .calibrated = calibration_record_confident,
        .valid = sensor->current_valid };
#if AMS_TEST_RELAXED
    /* One bad sample marks its whole window uncalibrated. Only the windows use
     * the held sample: the overcurrent trip never sees it. */
    static current_window_sample_t last_good;
    if(in.valid)
    {
        const float before_a = last_good.current_a;
        const bool steady = last_good.valid && (last_good.range == in.range) &&
            ((uint32_t)(sample_tick - last_good.tick) <= CURRENT_HELD_SAMPLE_MS) &&
            (fabsf(in.current_a - before_a) < CURRENT_STEADY_A);
        last_good = in;
        last_good.tick = sample_tick;
        /* Noise on a steady current looks like steps to the resistance learning. */
        if(steady) in.current_a = 0.5f * (in.current_a + before_a);
    }
    else if(last_good.valid &&
            ((uint32_t)(sample_tick - last_good.tick) <= CURRENT_HELD_SAMPLE_MS))
    {
        in = last_good;
    }
#endif
    float window_a = in.current_a;
#if AMS_CURRENT_STREAM
    /* The estimator gets the average of the last 20 ms, the fuse heat its RMS. The
     * trips above and the CAN window below keep the newest 2 ms. */
    if(sensor->average_valid) window_a = sensor->average_a;
    ams_current_window_set_rms(&app_data->current_window, window_a,
                               sensor->average_valid ? sensor->rms_a : fabsf(window_a));
#endif
    ams_current_window_set_sensor_metadata(
        &app_data->current_window, in.uncertainty_mA, in.range);
    ams_current_window_update(&app_data->current_window,
                              sample_tick,
                              window_a,
                              in.filtered_a,
                              in.valid,
                              in.calibrated,
                              in.calibration_id);

#if AMS_VEHICLE_60S
    ams_current_window_set_sensor_metadata(&app_data->can_current_window,
        in.uncertainty_mA, in.range);
    ams_current_window_update(&app_data->can_current_window, sample_tick,
        in.current_a, in.filtered_a, in.valid && !fault->sensor_fault,
        in.calibrated, in.calibration_id);
#endif

    /* The supervisor runs at a higher priority. Publish the scalar safety
     * fields in one short critical section so it cannot combine two samples. */
    taskENTER_CRITICAL();
    /* Current supervision uses the validated sensor sample with the active
     * coefficients, including the nominal defaults at startup. Power
     * authority uses the separate calibration metadata published above. */
    /* One bad ADC sample does not count as a lost sensor. The CAN frames and
     * the power limits still see every invalid sample. */
    if(sensor->current_valid)
    {
        app_data->current_last_valid_tick = sample_tick;
        app_data->current_seen_valid = true;
    }
    app_data->current_valid = sensor->current_valid ||
        (app_data->current_seen_valid &&
         ((uint32_t)(sample_tick - app_data->current_last_valid_tick) <=
          AMS_CURRENT_INVALID_GRACE_MS));
    app_data->current_selected_range = sensor->selected_range;
    app_data->current_meas_reason = sensor->reason;
    app_data->current = published_current;
    app_data->current_sample_tick = sample_tick;
    if(app_data->current_sample_sequence != UINT32_MAX)
    {
        app_data->current_sample_sequence++;
    }
    app_data->current_fault_state = *fault;
    app_data->current_sensor_fault = fault->sensor_fault;
    app_data->current_overcurrent_warning = fault->warning;
    app_data->current_overcurrent_pending = fault->pending;
    app_data->current_overcurrent_fault = fault->confirmed;
    app_data->current_fault_latched = fault->latched;
    app_data->current_fault_reason = fault->reason;
    app_data->current_fault_latched_reason = fault->latched_reason;
    app_data->current_fault_mode = fault->mode;

    app_data->current_fault = ((app_data->current_sensor_fault &&
                                !ams_reading_loss_tolerated(app_data, sample_tick)) ||
                               app_data->current_overcurrent_fault ||
                               app_data->current_fault_latched);
    taskEXIT_CRITICAL();
}

TaskHandle_t current_task_start(app_data_t *data)
{
    if(data == NULL)
    {
        return NULL;
    }

    if(current_task_handle == NULL)
    {
        current_task_handle = xTaskCreateStatic(current_task_fn,
                                                "current task",
                                                AMS_STACK_CURRENT_WORDS,
                                                (void *)data,
                                                CUR_PRIO,
                                                current_task_stack,
                                                &current_task_tcb);
    }

    return current_task_handle;
}

#if AMS_VEHICLE_60S
/* Measured DHAB calibration, compiled in from the build inputs. */
static current_sensor_calibration_record_t g_dhab_boot_record = {
    .calibration_id = (uint32_t)(AMS_DHAB_CAL_ID),
    .capture_time_s = (uint32_t)(AMS_DHAB_CAL_CAPTURE_TIME_S),
    .zero_offset_50a_mA = (int32_t)(AMS_DHAB_CAL_ZERO_OFFSET_50A_MA),
    .zero_offset_800a_mA = (int32_t)(AMS_DHAB_CAL_ZERO_OFFSET_800A_MA),
    .adc_vref_uV = (uint32_t)(AMS_DHAB_CAL_ADC_VREF_UV),
    .sensor_supply_uV = (uint32_t)(AMS_DHAB_CAL_SUPPLY_UV),
    .calibration_temp_deci_c = (int16_t)(AMS_DHAB_CAL_TEMP_DECI_C),
    .uncertainty_50a_mA = (uint16_t)(AMS_DHAB_CAL_UNCERTAINTY_50A_MA),
    .uncertainty_800a_mA = (uint16_t)(AMS_DHAB_CAL_UNCERTAINTY_800A_MA),
};
static current_sensor_zero_average_t g_dhab_zero;
#define CURRENT_ZERO_AVERAGE_MS 400u

/* Apply only in START with BMS_OK low: the shutdown loop is open, so the
 * AIRs are open and pack current is physically zero. The zero is measured
 * here at every power-up: a 5 V rail 1 % off already shifts it by 0.6 A, more
 * than the +/-0.2 A a fixed offset would have to match. Runs after the fault
 * update so a rejected attempt's reason is cleared by the next conversion
 * before fault evaluation sees it. */
static void current_task_try_boot_calibration(app_data_t *app_data,
                                              current_sensor_t *sensor)
{
    if(sensor->calibration_loaded_from_record)
    {
        return;
    }
    if((app_data->state != STATE_START) || app_data->bms_state)
    {
        g_dhab_zero.samples = 0u;
        return;
    }
    if(current_sensor_zero_average_step(&g_dhab_zero, sensor,
                                        CURRENT_ZERO_AVERAGE_MS / CURRENT_TASK_PERIOD_MS,
                                        &g_dhab_boot_record))
    {
        (void)current_sensor_calibration_apply(sensor, &g_dhab_boot_record, true);
    }
}

/* Until the zero is measured, a small reading is the sensor's zero error and
 * not pack current: do not latch the 1.2 A start-up current fault on it. */
static float current_task_fault_current(const app_data_t *app_data,
                                        const current_sensor_t *sensor,
                                        float published_a)
{
    return ((app_data->state == STATE_START) &&
            !sensor->calibration_loaded_from_record &&
            (fabsf(published_a) <= CURRENT_ZERO_AVERAGE_MAX_50A_A)) ? 0.0f : published_a;
}
#endif

#if AMS_CURRENT_STREAM
/* logic/current/fault_snapshot.h: for the log only. Seen at most one cycle late, so the
 * event is always inside the 20 ms that are kept. */
static void current_task_snapshot(const app_data_t *app_data, uint32_t now)
{
    static bool bms_before, limit_before, warning_before;
    taskENTER_CRITICAL();
    const bool bms = app_data->bms_state;
    const bool warning = app_data->current_overcurrent_warning;
    const bool limit = (app_data->power_can_snapshot.valid != 0u) && (app_data->power_state.backup_active == 0u) &&
                       (app_data->power_can_snapshot.discharge_current_a[1] > 0.0f);
    taskEXIT_CRITICAL();
    const uint8_t why = (uint8_t)(((bms_before && !bms) ? FAULT_SNAPSHOT_BMS_OK : 0u) |
                                  ((limit_before && !limit) ? FAULT_SNAPSHOT_LIMIT : 0u) |
                                  ((!warning_before && warning) ? FAULT_SNAPSHOT_OVERCURRENT : 0u));
    bms_before = bms;
    limit_before = limit;
    warning_before = warning;

    fault_snapshot_scale_t scale = {0};
    if(why != 0u)
    {
        float unused;
        const current_sensor_t *const s = &app_data->board.current_sensor;
        current_sensor_line(s, false, &scale.zero[0], &unused);
        current_sensor_line(s, true, &scale.zero[1], &scale.a_per_count_50a);
    }
    uint32_t end = 0u;
    const volatile uint32_t *const ring = current_stream_ring(&end);
    fault_snapshot_run(ring, CURRENT_STREAM_PAIRS, end, now, why, &scale);
}
#endif

#if AMS_VEHICLE_60S
#if AMS_CURRENT_STREAM
static uint16_t current_task_deci(float a, float most)
{
    const float scaled = a * 10.0f;
    return (uint16_t)(int32_t)((scaled > most) ? most : (scaled < -most) ? -most :
                               (scaled + ((scaled < 0.0f) ? -0.5f : 0.5f)));
}
#endif

/* 0x68C. Average and RMS only with the sample stream. */
static void current_task_send_fast(app_data_t *app_data, float current_a, bool valid)
{
    static uint8_t sequence;
    float scaled = current_a * 10.0f;
    if(!(scaled >= -32767.0f) || !(scaled <= 32767.0f))
    {
        scaled = 0.0f;
        valid = false;
    }
    const int16_t deci_a = (int16_t)(scaled + ((scaled < 0.0f) ? -0.5f : 0.5f));
    can_fast_current_t message = { .current = deci_a, .valid = valid, .sequence = sequence++ };
#if AMS_CURRENT_STREAM
    const current_sensor_t *const s = &app_data->board.current_sensor;
    if(s->average_valid)
    {
        message.average_valid = true;
        message.average = (int16_t)current_task_deci(s->average_a, 32767.0f);
        message.rms = current_task_deci(s->rms_a, 65535.0f);
    }
#endif
    uint8_t payload[8];
    can_fast_current_pack(&message, payload);
    (void)canbus_tx_fast(&app_data->board.canbus, CAN_ID_FAST_CURRENT, payload);
}
#endif

void current_task_fn(void *argument)
{
    app_data_t *app_data = (app_data_t *) argument;
    if(app_data == NULL)
    {
        vTaskDelete(NULL);
        return;
    }

    current_sensor_t *current_sensor = &app_data->board.current_sensor;

    TickType_t last_cycle = xTaskGetTickCount();
    for(;;)
    {

        /* This task owns normal DHAB sampling. The same bounded mutex is used
         * by bench-only calibration commands and by the ADBMS task when it
         * closes a current-integration window. */
        ams_current_window_lock();
        if(current_sensor_read_adc(current_sensor))
        {
            (void)current_sensor_convert(current_sensor);
        }
#if AMS_CURRENT_STREAM
        current_sensor_average(current_sensor);
        static uint32_t stream_starts;
        if(current_sensor->stream_starts != stream_starts)
        {
            stream_starts = current_sensor->stream_starts;
            ams_fault_log_event(AMS_FAULT_LOG_CURRENT_STREAM, 0u, stream_starts, 0u);
        }
#endif
        if(!current_sensor->current_valid) current_sensor->rejected_sample_count++;
        /* Sample completion, not task release before waiting on the mutex. */
        uint32_t sample_tick = osKernelGetTickCount();

        bool current_was_latched = app_data->current_fault_latched;
        current_fault_reason_t current_prev_latched_reason = app_data->current_fault_latched_reason;
        float published_current = current_sensor->current_valid ?
                                  current_sensor->current : app_data->current;
        current_fault_state_t next_fault = app_data->current_fault_state;

        current_fault_update(&next_fault,
                             current_task_fault_mode_from_state(app_data->state),
#if AMS_VEHICLE_60S
                             current_task_fault_current(app_data, current_sensor, published_current),
#else
                             published_current,
#endif
                             current_sensor->current_valid,
                             current_sensor->reason,
                             CURRENT_TASK_PERIOD_MS);
        current_task_publish_fault_state(app_data,
                                         &next_fault,
                                         current_sensor,
                                         published_current,
                                         sample_tick);
#if AMS_VEHICLE_60S
        current_task_try_boot_calibration(app_data, current_sensor);
        static uint8_t supply_cycle;
#if AMS_CURRENT_STREAM
        /* ADC1 is busy: only count the supply dips. */
        if(current_stream_running())
        {
            chip_supply_watch();
        }
        else
#endif
        if((++supply_cycle % (CURRENT_FREQ / 10u)) == 0u) chip_supply_sample();
#endif
        ams_current_window_unlock();
#if AMS_VEHICLE_60S
        current_task_send_fast(app_data, published_current,
                               current_sensor->current_valid && !next_fault.sensor_fault);
#endif

        if(app_data->current_fault_latched &&
           (!current_was_latched ||
            (current_prev_latched_reason != app_data->current_fault_latched_reason)))
        {
            ams_fault_log_event(AMS_FAULT_LOG_CURRENT_LATCH,
                                (uint16_t)app_data->current_fault_latched_reason,
                                current_task_abs_deciamps(app_data->current_fault_state.abs_current_a),
                                (uint32_t)app_data->current_fault_mode);
        }

        if((!app_data->current_valid &&
            !ams_reading_loss_tolerated(app_data, osKernelGetTickCount())) ||
           app_data->current_fault)
        {
            set_bms(0);
        }

#if AMS_CURRENT_STREAM
        current_task_snapshot(app_data, sample_tick);
#endif
        ams_heartbeat_kick(app_data, AMS_HEARTBEAT_CURRENT, osKernelGetTickCount());
        (void)task_wait_next(&last_cycle, pdMS_TO_TICKS(CURRENT_TASK_PERIOD_MS));
    }
}
