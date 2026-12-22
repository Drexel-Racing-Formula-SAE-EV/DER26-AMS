/* Runs the real scan-task and current-task code: one bad reading must not drop
 * BMS_OK, a lost measurement must, inside 0.5 s. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "Core/Src/tasks/adbms_task.c"
#include "Core/Src/tasks/current_task.c"
#include "Core/Src/ext_drivers/current_fault.c"

app_data_t app;
static uint32_t now_ms;
static unsigned bms_low;
static uint16_t cell_max_mv = 3700u;
void set_bms(bool state) { if(!state) bms_low++; }
uint32_t osKernelGetTickCount(void) { return now_ms; }
uint32_t HAL_GetTick(void) { return now_ms; }
void vPortEnterCritical(void) { }
void vPortExitCritical(void) { }
const adbms6830_diag_health_t *adbms6830_diag_health_get(const adbms6830_driver_t *dev) { (void)dev; return NULL; }
#define CHECK(x) do { if(!(x)) { printf("FAIL %d: %s\n", __LINE__, #x); exit(1); } } while(0)

static void scan(voltage_fault_state_t *f, accumulator_t *acc, bool ok)
{
    now_ms += 100u;
    acc->voltage_full_updated = ok;
    acc->updated_voltage_count = ok ? accumulator_required_cell_count() : 0u;
    acc->usable_voltage_count = accumulator_required_cell_count();
    acc->voltage_full_usable = true;
    acc->max_voltage_mv = cell_max_mv; acc->min_voltage_mv = 3650u;
    voltage_fault_update_at(f, acc, now_ms, false);
    adbms_task_publish_voltage_state(&app, f, acc);
}

/* Alternates a and b every sample; returns ms to trip, 0 = never in 5 s. */
static unsigned trip_ms(current_fault_mode_t mode, float a, float b, unsigned bad_every)
{
    current_fault_state_t f; current_fault_init(&f);
    for(unsigned k = 1u; k <= 250u; k++)
    {
        const bool ok = (bad_every == 0u) || ((k % bad_every) != 0u);
        current_fault_update(&f, mode, (k & 1u) ? a : b, ok, CURRENT_SENSOR_REASON_ADC_READ, 20u);
        if(f.latched) return k * 20u;
    }
    return 0u;
}

static void overcurrent(void)
{
    const float d = CURRENT_DIRECTION_DISCHARGE_POSITIVE ? 1.0f : -1.0f;
    const current_fault_mode_t drive = CURRENT_FAULT_MODE_DRIVE;
    CHECK(trip_ms(drive, 90*d, 90*d, 0) == 500u);   CHECK(trip_ms(drive, 130*d, 130*d, 0) == 100u);
    CHECK(trip_ms(drive, 250*d, 250*d, 0) == 40u);  CHECK(trip_ms(drive, 84*d, 84*d, 0) == 0u);
    CHECK(trip_ms(drive, 118*d, 122*d, 0) == 500u); /* used to never trip */
    CHECK(trip_ms(drive, 238*d, 242*d, 0) == 100u);
    CHECK(trip_ms(CURRENT_FAULT_MODE_CHARGE, 35, 35, 0) == 20u);
    CHECK(trip_ms(drive, 250*d, 20*d, 0) == 0u);    /* single spikes */
    CHECK(trip_ms(drive, -29*d, -31*d, 0) == 500u); CHECK(trip_ms(CURRENT_FAULT_MODE_CHARGE, 14, 16, 0) == 500u);
    CHECK(trip_ms(CURRENT_FAULT_MODE_PRECHARGE, 1.9f*d, 2.1f*d, 0) == 200u);
    const unsigned noisy = trip_ms(drive, 90*d, 90*d, 5); CHECK(noisy >= 500u && noisy <= 700u); /* bad samples only delay it */
}

/* A dead channel must never hide a current: mV-exact counts for each channel. */
static bool channels(double a50, double a800, float *out)
{
    current_sensor_t c; ADC_HandleTypeDef lo, hi;
    current_sensor_init(&c, &lo, &hi, 0u, 1u);
    c.count_low = (uint16_t)((2.5 + 0.04 * a50) * 0.6 / 3.3 * 4095.0 + 0.5);
    c.count_high = (uint16_t)((2.5 + 0.0025 * a800) * 0.6 / 3.3 * 4095.0 + 0.5);
    c.count_low_fresh = c.count_high_fresh = c.last_read_ok = true;
    *out = fabsf(current_sensor_convert(&c));
    return c.current_valid;
}

static void current_channels(void)
{
    float a;
    for(int sign = -1; sign <= 1; sign += 2)
    {
        CHECK(channels(0, 0, &a) && a < 1.0f);           CHECK(channels(sign * 30, sign * 30, &a) && a > 28.0f);
        CHECK(channels(sign * 5, sign * -15, &a));        /* 800 A channel offset at low current */
        CHECK(channels(sign * 54, sign * 240, &a) && a > 230.0f);
        CHECK(channels(sign * 47, sign * 40, &a));
        CHECK(!channels(0, sign * 60, &a));               /* 50 A channel dead */
        CHECK(!channels(sign * 5, sign * -240, &a));
        CHECK(!channels(sign * 54, 0, &a));               /* 800 A channel dead */
        CHECK(!channels(sign * 54, sign * -100, &a));
    }
}

int main(void)
{
    overcurrent();
    current_channels();
    static accumulator_t acc;
    voltage_fault_state_t f;
    voltage_fault_init(&f);
    acc.voltage_startup_scan_complete = true;
    acc.smb.ics = acc.smb_ics; acc.smb.num_ics = NSMBS; acc.smb.monitored_cell_count = NCELLS;
    memset(&app, 0, sizeof(app));
    app.state = STATE_DISCARGE;

    /* Cell scans. */
    scan(&f, &acc, false); CHECK(app.voltage_fault);          /* never had a good scan */
    scan(&f, &acc, true);  CHECK(!app.voltage_fault && app.voltage_valid);
    bms_low = 0u;
    for(unsigned k = 0u; k < 20u; k++)                         /* one bad scan in three */
    {
        scan(&f, &acc, (k % 3u) != 0u);
        CHECK(!app.voltage_fault && (bms_low == 0u));
        CHECK(app.voltage_read_fault == ((k % 3u) == 0u));    /* torque still cut */
    }
    scan(&f, &acc, true);
    const uint32_t good = now_ms;
    while(!app.voltage_fault) { scan(&f, &acc, false); CHECK(now_ms - good < 1000u); }
    printf("lost cell data: BMS_OK low %u ms after the last good scan\n", (unsigned)(now_ms - good));
    CHECK((now_ms - good <= 400u) && (bms_low == 1u));
    /* Loose sense wire: one scan over the limit is not a trip, two are. */
    scan(&f, &acc, true); scan(&f, &acc, true);
    cell_max_mv = 4400u; scan(&f, &acc, true); CHECK(!app.voltage_fault);
    cell_max_mv = 3700u; scan(&f, &acc, true); CHECK(!app.voltage_fault);
    cell_max_mv = 4210u; scan(&f, &acc, true); CHECK(!app.voltage_fault && app.charge_voltage_stop);
    scan(&f, &acc, true); CHECK(app.voltage_fault && app.voltage_fault_latched);
    cell_max_mv = 3700u; voltage_fault_init(&f); scan(&f, &acc, true);
    app.state = STATE_CHARGE; scan(&f, &acc, true); scan(&f, &acc, false);
    CHECK(app.voltage_fault);                                  /* charging: no allowance */
    app.state = STATE_DISCARGE;

    /* Status and configuration checks. */
    uint8_t streak = 0u;
    CHECK(adbms_diag_confirm(&streak, true, 0u));              /* never verified */
    CHECK(!adbms_diag_confirm(&streak, false, 0u));
    for(unsigned pass = 0u; pass < 2u; pass++)
    {
        for(unsigned k = 1u; k < AMS_ADBMS_DIAG_CONFIRM_FAILS; k++) CHECK(!adbms_diag_confirm(&streak, true, 50u));
        if(pass == 0u) CHECK(!adbms_diag_confirm(&streak, false, 50u));
    }
    CHECK(adbms_diag_confirm(&streak, true, 50u));

    /* Current sensor. */
    static current_sensor_t s;
    current_fault_state_t cf = {0};
    s.current_valid = false;
    current_task_publish_fault_state(&app, &cf, &s, 0.0f, now_ms); CHECK(!app.current_valid);
    s.current_valid = true;
    current_task_publish_fault_state(&app, &cf, &s, 0.0f, now_ms); CHECK(app.current_valid);
    s.current_valid = false;
    for(unsigned k = 1u; k <= 21u; k++)
    {
        now_ms += 20u;
        current_task_publish_fault_state(&app, &cf, &s, 0.0f, now_ms);
        CHECK(app.current_valid == (k <= AMS_CURRENT_INVALID_GRACE_MS / 20u));
    }
    puts("PASS measurement headroom");
    return 0;
}
