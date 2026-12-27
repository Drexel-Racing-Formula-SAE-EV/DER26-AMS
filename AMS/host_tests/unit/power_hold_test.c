/*
 * power_hold_test.c
 * Author: Mahad Faisal* (2026)
 *
 * One bad scan must not cut the power limit: the last limit is held for up to
 * AMS_POWER_LIMIT_HOLD_MS after the last good solve, and never longer or higher.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "logic/estimator/ams_estimator_lut.h"
#include "logic/power_limit/ams_power_can.h"
#include "logic/power_limit/ams_power_state.h"

#define CHECK(x) do { if(!(x)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #x); exit(1); } } while(0)
#define SCAN_MS 100u
#define HOLD_MS AMS_POWER_LIMIT_HOLD_MS

uint32_t osKernelGetTickCount(void) { return 0u; }
void vPortEnterCritical(void) {}
void vPortExitCritical(void) {}

static ams_measurement_snapshot_t m;
static ams_estimator_t est;
static ams_power_policy_t policy;
static ams_power_state_t state;
static uint32_t now;

static void set_up(void)
{
    memset(&m, 0, sizeof(m));
    memset(&est, 0, sizeof(est));
    memset(&policy, 0, sizeof(policy));
    m.validity_flags = AMS_MEAS_VALID_VOLTAGE | AMS_MEAS_VALID_TEMPERATURE |
                       AMS_MEAS_VALID_CURRENT | AMS_MEAS_BALANCE_RECOVERED;
    m.current.valid = true;
    m.current.calibration_record_confident = true;
    m.current.calibration_id = 42u;
    m.current.uncertainty_mA = 500u;
    est.enabled = 1u;
    est.instance_count = AMS_SOP_SEGMENTS;
    for(unsigned s = 0u; s < AMS_SOP_SEGMENTS; s++)
    {
        m.cell_usable_mask[s] = AMS_SOP_FULL_CELL_MASK;
        m.temp_usable_mask[s] = 0x00FFFFFFu;
        for(unsigned c = 0u; c < AMS_SOP_CELLS_PER_SEGMENT; c++) m.cell_mv[s][c] = 3750u;
        for(unsigned t = 0u; t < NTEMPS; t++) m.temp_deci_c[s][t] = 270;
        ams_ekf_instance_t *e = &est.inst[s];
        e->cfg.enabled = 1u;
        e->cfg.first_series_group = (uint16_t)(s * AMS_SOP_CELLS_PER_SEGMENT);
        e->cfg.series_group_count = AMS_SOP_CELLS_PER_SEGMENT;
        e->cfg.parallel_cell_count = 6.0f;
        e->soc = 0.55f;
        e->r0_ohm = ams_p42a_r0_ohm(0.55f, 28.0f);
        e->t_core_C = 28.0f;
        e->p_soc = 1.0e-6f; e->p_vp1 = 1.0e-7f; e->p_vp2 = 1.0e-7f; e->p_r0 = 1.0e-9f;
        e->valid = 1u;
        e->acquisition.state = AMS_EKF_ACQ_COMPLETE;
        e->acquisition.anchor_count = 1u;
    }
    policy.operating_mode = AMS_SOP_MODE_DRIVE;
    policy.discharge_authorized = 1u;
    policy.regen_authorized = 1u;
    policy.current_calibrated = 1u;
    policy.current_polarity_validated = 1u;
    ams_power_state_init(&state);
}

static bool scan(uint32_t after_ms)
{
    now += after_ms;
    m.sequence++;
    m.publication_tick = m.voltage_complete_tick = now;
    return ams_power_state_update(&state, &m, &est, &policy, now, (float)after_ms / 1000.0f);
}
static bool bad_scan(uint32_t after_ms)
{
    const uint32_t flags = m.validity_flags;
    m.validity_flags &= ~AMS_MEAS_VALID_VOLTAGE;
    const bool ok = scan(after_ms);
    m.validity_flags = flags;
    return ok;
}
static float limit(void) { return state.can_snapshot.discharge_current_a[1]; }
static float regen(void) { return -state.can_snapshot.charge_current_a[1]; }
static void ready(void)
{
    set_up();
    for(unsigned i = 0u; i < 60u; i++) CHECK(scan(SCAN_MS));
    CHECK(limit() > 60.0f && regen() > 1.0f && state.hold_count == 0u);
}
static void is_zero(void)
{
    CHECK(limit() == 0.0f && regen() == 0.0f && !state.can_snapshot.valid);
    CHECK(state.can_snapshot.discharge_power_w_1s == 0.0f);
    CHECK(!state.limit_held && ams_power_state_hold_left_ms(&state, now) == UINT32_MAX);
}
/* Held: nothing the ECU sees may rise, and the timestamps stay old. */
static void is_held(const ams_power_can_snapshot_t *good)
{
    const ams_power_can_snapshot_t *s = &state.can_snapshot;
    CHECK(s->valid && s->authority_valid && state.limit_held);
    CHECK(memcmp(s->discharge_current_a, good->discharge_current_a, sizeof(s->discharge_current_a)) == 0);
    CHECK(memcmp(s->charge_current_a, good->charge_current_a, sizeof(s->charge_current_a)) == 0);
    CHECK(s->discharge_power_w_1s == good->discharge_power_w_1s && s->charge_power_w_1s == good->charge_power_w_1s);
    CHECK(s->solve_timestamp_ms == good->solve_timestamp_ms);
    CHECK(s->measurement_timestamp_ms == good->measurement_timestamp_ms);
    CHECK(s->measurement_sequence == good->measurement_sequence);
}

static void test_short_dropouts(void)
{
    for(unsigned bad = 1u; bad <= 2u; bad++)
    {
        ready();
        const ams_power_can_snapshot_t good = state.can_snapshot;
        for(unsigned i = 0u; i < bad; i++) { CHECK(!bad_scan(SCAN_MS)); is_held(&good); }
        CHECK(state.hold_count == bad);
        CHECK(ams_power_state_hold_left_ms(&state, now) == HOLD_MS + 1u - bad * SCAN_MS);
        CHECK(scan(SCAN_MS));
        CHECK(!state.limit_held && fabsf(limit() - good.discharge_current_a[1]) < 0.5f);
        CHECK(state.can_snapshot.solve_timestamp_ms == now);
    }
    /* Still climbing: carry on from the held limit at the normal rate. */
    set_up();
    for(unsigned i = 0u; i < 10u; i++) CHECK(scan(SCAN_MS));
    const float climbing = limit();
    CHECK(climbing > 5.0f && climbing < 40.0f);
    CHECK(!bad_scan(SCAN_MS) && limit() == climbing);
    CHECK(scan(SCAN_MS) && limit() > climbing && limit() < climbing + 2.1f);
}

/* A chip that reset has no thermistor and no cell for a scan or two. */
static void test_one_chip_without_readings(void)
{
    ready();
    const ams_power_can_snapshot_t good = state.can_snapshot;
    const uint32_t temps = m.temp_usable_mask[1];
    m.temp_usable_mask[1] = 0u;
    CHECK(!bad_scan(SCAN_MS)); is_held(&good);
    m.temp_usable_mask[1] = temps;
    CHECK(scan(SCAN_MS) && !state.limit_held);
    /* A number that is wrong still gives 0 A at once. */
    est.inst[1].r0_ohm = NAN;
    CHECK(!bad_scan(SCAN_MS)); is_zero();
}

static void test_long_dropout(void)
{
    ready();
    const float good = limit();
    CHECK(!bad_scan(100u) && limit() == good);
    CHECK(!bad_scan(HOLD_MS - 100u) && limit() == good);    /* the last ms */
    CHECK(ams_power_state_hold_left_ms(&state, now + 1u) == 0u);
    CHECK(!bad_scan(1u)); is_zero();
    CHECK(!bad_scan(100u)); is_zero();
    CHECK(state.hold_count == 2u);
    unsigned scans = 0u;
    float last = 0.0f;
    while(limit() < good - 0.5f)
    {
        /* 40 A/s for the first scan, then 20 A/s, as before */
        CHECK(scan(SCAN_MS) && limit() - last < ((scans == 0u) ? 4.1f : 2.1f));
        last = limit();
        CHECK(++scans < 60u);
    }
    CHECK(scans > 30u);
}

static void test_alternating(void)
{
    ready();
    for(unsigned i = 0u; i < 50u; i++)
    {
        CHECK(!bad_scan(90u) && state.limit_held);
        CHECK(ams_power_state_hold_left_ms(&state, now) == HOLD_MS - 89u);
        CHECK(scan(90u) && !state.limit_held);
    }
    const ams_power_can_snapshot_t good = state.can_snapshot;
    CHECK(!bad_scan(HOLD_MS - 50u)); is_held(&good);
    CHECK(!bad_scan(60u)); is_zero();
}

static void test_permission_lost(void)
{
    ready();    /* BMS_OK drop, hard fault or output inhibit: both directions */
    CHECK(!bad_scan(50u) && limit() > 0.0f);
    policy.discharge_authorized = policy.regen_authorized = 0u;
    CHECK(!bad_scan(50u) && limit() == 0.0f && regen() == 0.0f);
    CHECK(state.can_snapshot.discharge_power_w_1s == 0.0f && state.can_snapshot.charge_power_w_1s == 0.0f);
    policy.discharge_authorized = policy.regen_authorized = 1u;
    CHECK(!bad_scan(50u) && limit() == 0.0f && regen() == 0.0f);
    CHECK(scan(50u) && limit() < 2.1f);

    ready();    /* one direction only */
    const float drive = limit(), brake = regen();
    policy.regen_authorized = 0u;
    CHECK(!bad_scan(50u) && limit() == drive && regen() == 0.0f);
    ready();
    policy.discharge_authorized = 0u;
    CHECK(!bad_scan(50u) && limit() == 0.0f && regen() == brake);
    ready();    /* left drive */
    policy.operating_mode = AMS_SOP_MODE_IDLE;
    CHECK(!bad_scan(50u) && limit() == 0.0f && regen() == 0.0f);

    set_up();   /* charging, then the charger is no longer allowed */
    policy.operating_mode = AMS_SOP_MODE_CHARGE;
    policy.charger_authorized = 1u;
    for(unsigned i = 0u; i < 60u; i++) CHECK(scan(SCAN_MS));
    CHECK(regen() > 1.0f && limit() == 0.0f);
    const float charge = regen();
    CHECK(!bad_scan(50u) && regen() == charge);
    policy.charger_authorized = 0u;
    CHECK(!bad_scan(50u) && regen() == 0.0f);
}

static void test_each_reason(void)
{
    static const struct { uint32_t reason; bool held; } cases[] = {
        {AMS_SOP_REASON_MEASUREMENT_INVALID, true},
        {AMS_SOP_REASON_MEASUREMENT_STALE, true},
        {AMS_SOP_REASON_ESTIMATOR_INVALID, true},
        {AMS_SOP_REASON_CURRENT_UNCALIBRATED, false},
        {AMS_SOP_REASON_CURRENT_POLARITY, false},
        {AMS_SOP_REASON_INCOMPLETE_TOPOLOGY, false},
        {AMS_SOP_REASON_MODEL_DOMAIN, false},
        {AMS_SOP_REASON_BALANCE_RECOVERY, false},
        {AMS_SOP_REASON_CONFIGURATION, false},
        {AMS_SOP_REASON_NUMERIC, false},
        {AMS_SOP_REASON_ESTIMATOR_UNACQUIRED, false}};
    uint32_t covered = 0u;
    for(unsigned i = 0u; i < sizeof(cases) / sizeof(cases[0]); i++)
        for(unsigned with_bad_scan = 0u; with_bad_scan < 2u; with_bad_scan++)
        {
            ready();
            covered |= cases[i].reason;
            switch(cases[i].reason)
            {
            case AMS_SOP_REASON_MEASUREMENT_INVALID: m.validity_flags &= ~AMS_MEAS_VALID_TEMPERATURE; break;
            case AMS_SOP_REASON_MEASUREMENT_STALE: m.cell_age_ms[1][3] = 5000u; break;
            case AMS_SOP_REASON_ESTIMATOR_INVALID: est.inst[2].valid = 0u; break;
            case AMS_SOP_REASON_CURRENT_UNCALIBRATED: m.current.calibration_record_confident = false; break;
            case AMS_SOP_REASON_CURRENT_POLARITY: policy.current_polarity_validated = 0u; break;
            case AMS_SOP_REASON_INCOMPLETE_TOPOLOGY: est.inst[1].cfg.series_group_count = 3u; break;
            case AMS_SOP_REASON_MODEL_DOMAIN: est.inst[0].model_domain_flags = AMS_EKF_MODEL_DOMAIN_TEMP_LOW; break;
            case AMS_SOP_REASON_BALANCE_RECOVERY: m.validity_flags &= ~AMS_MEAS_BALANCE_RECOVERED; break;
            case AMS_SOP_REASON_CONFIGURATION: state.sop_config.max_measurement_age_ms = -1.0f; break;
            case AMS_SOP_REASON_NUMERIC: est.inst[3].soc = NAN; break;
            default: est.inst[0].acquisition.state = 0u; break;
            }
            const float good = limit();
            CHECK(!(with_bad_scan ? bad_scan(SCAN_MS) : scan(SCAN_MS)));
            CHECK((state.raw_result.reason_flags & cases[i].reason) != 0u);
            if(cases[i].held) CHECK(state.limit_held && limit() == good); else is_zero();
        }
    CHECK(covered == ams_sop_fatal_reasons());
}

static void test_start_up_and_invalidate(void)
{
    set_up();
    for(unsigned i = 0u; i < 3u; i++) { CHECK(!bad_scan(50u)); is_zero(); }
    CHECK(state.hold_count == 0u && scan(50u) && limit() < 2.1f);
    ready();
    CHECK(!bad_scan(50u) && state.limit_held);
    ams_power_state_invalidate(&state, now, AMS_SOP_REASON_MEASUREMENT_STALE); is_zero();
    CHECK(!bad_scan(50u)); is_zero();
}

/* The hold and the ages work across the tick wrap, and the ECU's 500 ms check
 * still ends a held limit that nobody updates. */
static void test_age_check(void)
{
    now = UINT32_MAX - 6050u;
    ready();                                    /* last good solve 50 ms before the wrap */
    const uint32_t solved = now;
    CHECK(!bad_scan(100u) && limit() > 0.0f && now < solved);
    uint8_t frame[8];
    ams_power_can_encode_dcl(&state.can_snapshot, 1u, solved + 500u, frame);
    CHECK(((frame[2] << 8) | frame[3]) > 600);
    ams_power_can_encode_dcl(&state.can_snapshot, 1u, solved + 501u, frame);
    CHECK(((frame[2] << 8) | frame[3]) == 0);
    now = 0u;
}

int main(void)
{
    now = 1000u;
    test_short_dropouts();          puts("PASS one and two bad scans: held, then carries on");
    test_one_chip_without_readings();
    test_long_dropout();            puts("PASS past the hold time: 0 A, then the slow climb");
    test_alternating();             puts("PASS alternating scans never stretch a hold");
    test_permission_lost();         puts("PASS a direction that is not allowed goes to 0 A at once");
    test_each_reason();             puts("PASS only the three listed reasons are held");
    test_start_up_and_invalidate(); puts("PASS nothing to hold after start-up or an invalidate");
    test_age_check();               puts("PASS tick wrap and the 500 ms CAN age check");
    return 0;
}
