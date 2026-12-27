/*
 * cell_info_test.c
 * Author: Mahad Faisal* (2026)
 *
 * Weakest-cell charge and the 0x6C1 frame bytes.
 */
#include "logic/cells/ams_cell_info.h"
#include "logic/faults/ams_problem_log.h"
#include "logic/estimator/ams_estimator_lut.h"
#include "shared/diag/chip_supply.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* The ECU decodes these same bytes in ECU/host_tests/power/ams_cell_info_test.c.
 * Change both together. */
static const uint8_t golden_full[8] =
    { 0x0F, 0x2A, 0x03, 0x02, 0x02, 0x3D, 0x27, 0x1E };
static const uint8_t golden_unknown[8] =
    { 0x00, 0x2B, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

static ams_estimator_t est;
static ams_measurement_snapshot_t m;
static ams_weak_cell_t weak;

static void set_cells(uint8_t seg, float soc)
{
    for(uint8_t cell = 0u; cell < NCELLS; cell++)
    {
        m.cell_mv[seg][cell] =
            (uint16_t)(ams_p42a_ocv_v(soc, 25.0f) * 1000.0f + 0.5f);
    }
}

/* What the segment filter converges to at rest: the average cell voltage. */
static void settle(uint8_t seg)
{
    uint32_t sum = 0u;
    for(uint8_t cell = 0u; cell < NCELLS; cell++) sum += m.cell_mv[seg][cell];
    const float average = (float)sum / (float)NCELLS * 0.001f;
    float soc = 0.0f;
    while(ams_p42a_ocv_v(soc, 25.0f) < average) soc += 0.0001f;
    est.inst[seg].soc = soc;
}

static void setup(void)
{
    memset(&est, 0, sizeof(est));
    memset(&m, 0, sizeof(m));
    memset(&weak, 0, sizeof(weak));
    est.instance_count = NSMBS;
    m.current.valid = true;
    m.voltage_complete_tick = 5000u;
    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        ams_ekf_instance_t *inst = &est.inst[seg];
        inst->cfg.first_series_group = (uint16_t)(seg * NCELLS);
        inst->cfg.series_group_count = NCELLS;
        inst->valid = 1u;
        inst->acquisition.state = AMS_EKF_ACQ_COMPLETE;
        inst->t_core_C = 25.0f;
        set_cells(seg, 0.60f);
        settle(seg);
    }
}

static void test_weakest_cell(void)
{
    /* One cell 5% behind the rest, as in the review finding. */
    for(int percent = 15; percent <= 90; percent += 5)
    {
        const float soc = (float)percent * 0.01f;
        setup();
        for(uint8_t seg = 0u; seg < NSMBS; seg++) { set_cells(seg, soc); settle(seg); }
        m.cell_mv[2][7] =
            (uint16_t)(ams_p42a_ocv_v(soc - 0.05f, 25.0f) * 1000.0f + 0.5f);
        settle(2u);
        ams_weak_cell_update(&weak, &m, &est);
        assert(weak.valid && !weak.held && weak.segment == 2u && weak.cell == 7u);
        assert(fabsf(weak.soc - (soc - 0.05f)) < 0.003f);
    }

    /* Driving: the difference is held and follows the segment. */
    const float at_rest = weak.soc;
    m.current.latest_A = m.current.rms_A = 60.0f;
    m.cell_mv[1][3] = 3000u;
    for(uint8_t seg = 0u; seg < NSMBS; seg++) est.inst[seg].soc -= 0.10f;
    ams_weak_cell_update(&weak, &m, &est);
    assert(weak.valid && weak.held && weak.segment == 2u && weak.cell == 7u);
    assert(fabsf(weak.soc - (at_rest - 0.10f)) < 0.0005f);

    /* Current is back to zero, but the cells have not recovered yet. */
    m.current.latest_A = m.current.rms_A = 0.0f;
    est.inst[0].vp2_V = 0.03f;
    ams_weak_cell_update(&weak, &m, &est);
    assert(weak.held && weak.segment == 2u);
}

static void test_not_known(void)
{
    /* No rest seen yet. */
    setup();
    m.current.latest_A = m.current.rms_A = 60.0f;
    ams_weak_cell_update(&weak, &m, &est);
    assert(!weak.valid);
    m.current.latest_A = m.current.rms_A = NAN;
    ams_weak_cell_update(&weak, &m, &est);
    assert(!weak.valid);

    /* The segment charge is still the starting guess, or has no reading. */
    setup();
    est.inst[1].acquisition.state = AMS_EKF_ACQ_COLLECTING;
    ams_weak_cell_update(&weak, &m, &est);
    assert(!weak.valid);
    setup();
    est.inst[1].valid = 0u;
    ams_weak_cell_update(&weak, &m, &est);
    assert(!weak.valid);

    /* An empty cell reads 0, not a negative charge. */
    setup();
    m.cell_mv[0][0] = 2000u;
    ams_weak_cell_update(&weak, &m, &est);
    assert(weak.valid && weak.soc < 0.0002f);
}

static void test_frame(void)
{
    ams_cell_info_t info;
    uint8_t d[8];

    memset(&info, 0, sizeof(info));
    ams_cell_info_encode(&info, 0x2Bu, 0u, d);
    assert(memcmp(d, golden_unknown, 8u) == 0);

    info.reset_count_valid = true;
    info.reset_count = 3u;
    info.chain_restart_count = 2u;
    info.parallel_valid = true;
    info.parallel_warning = true;
    info.parallel_suspect_mask[1] = 0x4000u;
    info.parallel_suspect_mask[3] = 0x0001u;
    info.weakest.valid = true;
    info.weakest.soc = 0.573f;
    info.weakest.segment = 2u;
    info.weakest.cell = 7u;
    info.weakest.tick = 0xFFFFFF00u;
    ams_cell_info_encode(&info, 0x2Au, 0xFFFFFF00u + 1000u, d);
    assert(memcmp(d, golden_full, 8u) == 0);

    /* Held, then too old to send. */
    info.weakest.held = true;
    ams_cell_info_encode(&info, 0u, 0xFFFFFF00u, d);
    assert(d[0] == 0x1Fu);
    ams_cell_info_encode(&info, 0u, 0xFFFFFF00u + 1001u, d);
    assert(d[0] == 0x07u && d[4] == 0xFFu && d[5] == 0xFFu && d[6] == 0xFFu);

    info.reset_count = 255u;
    info.chain_restart_count = 1000000u;
    info.parallel_warning = false;
    ams_cell_info_encode(&info, 0u, 0u, d);
    assert(d[2] == 0xFEu && d[3] == 0xFEu && d[7] == 0xFFu);
    assert((d[0] & (AMS_CELL_INFO_PARALLEL_VALID | AMS_CELL_INFO_PARALLEL_WARN)) ==
           AMS_CELL_INFO_PARALLEL_VALID);
}

/* The ECU decodes these bytes in ECU/host_tests/power/ams_chip_reset_test.c. */
static void test_chip_reset_frame(void)
{
    static const uint8_t none[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
    static const uint8_t quiet[8] = { 0x07, 0x04, 0x04, 0x01, 0x04, 0x06, 0x01, 0x00 };
    static const uint8_t running[8] = { 0x08, 0x09, 0x03, 0xFF, 0xFF, 0x06, 0x02, 0x00 };
    ams_chip_reset_event_t event;
    uint8_t d[8];

    memset(&event, 0, sizeof(event));
    ams_chip_reset_encode(&event, d);
    assert(memcmp(d, none, 8u) == 0);
    event = (ams_chip_reset_event_t){ .sequence = 7u, .chip_mask = 0x04u,
        .duration_ms = 260u, .quiet_count = 6u, .full_count = 1u };
    ams_chip_reset_encode(&event, d);
    assert(memcmp(d, quiet, 8u) == 0);
    event = (ams_chip_reset_event_t){ .sequence = 8u, .chip_mask = 0x09u, .full = true,
        .bms_dropped = true, .duration_ms = 0xFFFFu, .quiet_count = 6u, .full_count = 2u };
    ams_chip_reset_encode(&event, d);
    assert(memcmp(d, running, 8u) == 0);
    event.quiet_count = 300u;
    event.duration_ms = 1200u;
    ams_chip_reset_encode(&event, d);
    assert(d[2] == 0x07u && d[3] == 0x04u && d[4] == 0xB0u && d[5] == 0xFEu);
}

/* The ECU decodes these bytes in ECU/host_tests/power/ams_problem_log_test.c. */
static void test_problem_log_frames(void)
{
    static const uint8_t reason[8] = { 0xB3, 0x01, 0x01, 0x10, 0x81, 0x12, 14, 9 };
    static const uint8_t noise[8] = { 0x12, 5, 255, 0, 2, 4, 7, 0 };
    uint8_t d[8];
    const ams_status_reason_t r = { .blockers = 0x010110u,
        .flags = AMS_STATUS_REASON_BMS_OK | AMS_STATUS_REASON_LIMIT_HELD,
        .limit_reason = AMS_LIMIT_REASON_FATAL_BIT + 1u, .place = AMS_REASON_PLACE_CELL,
        .segment = 2u, .index = 14u, .detail = 9u };
    ams_status_reason_encode(&r, 0x2Bu, d);
    assert(memcmp(d, reason, 8u) == 0);

    const ams_noise_count_t last = { .bad_reply = {10u, 0u, 0u, UINT32_MAX}, .bus_off = 3u };
    const ams_noise_count_t now = { .bad_reply = {15u, 300u, 0u, 1u}, .spi_error = 4u,
        .rejected_current = 7u, .bus_off = 5u };
    ams_noise_encode(&now, &last, 0x11u, d);
    assert(memcmp(d, noise, 8u) == 0);
    ams_noise_count_t changed = now;
    changed.reg_changed = 13u; changed.brownout_code = 4u;
    ams_noise_encode(&changed, &last, 0x11u, d);
    assert(d[7] == 0x8Du && memcmp(d, noise, 7u) == 0);
}

static void test_supply_frames(void)
{
    static const uint8_t chip[8] = { 0x32, 1, 0x13, 0x88, 0xFF, 0xCE, 0x0C, 0x80 };
    static const uint8_t cpu[8] = { 0x34, 0x21, 0x0C, 0xDA, 0x01, 0x9C, 0, 7 };
    uint8_t d[8];
    const ams_supply_t c = { .valid = true, .supply_mv = 5000, .digital_mv = 3200, .temp_deci_c = -50 };
    ams_supply_encode(&c, 2u, 0x13u, d);
    assert(memcmp(d, chip, 8u) == 0);
    const ams_supply_t p = { .valid = true, .supply_mv = 3290, .temp_deci_c = 412, .dips = 7u,
        .reset_reason = CHIP_RESET_BROWN_OUT };
    ams_supply_encode(&p, 4u, 3u, d);
    assert(memcmp(d, cpu, 8u) == 0);
}

/* Factory values as on a real part: 1.21 V reference, 0.76 V at 25 C, 2.5 mV per C. */
static void test_processor_supply(void)
{
    chip_supply_t s = {0};
    assert(chip_supply_convert(5u * 1500u, 5u * 960u, 1500u, 960u, 1208u, &s));
    assert(s.supply_mv == 3300u && s.temp_deci_c == 300);
    /* 2 % low: every reading is 2 % high, the temperature is still right */
    assert(chip_supply_convert((5u * 1500u * 3300u) / 3234u, (5u * 1208u * 3300u) / 3234u,
                               1500u, 960u, 1208u, &s));
    assert(s.supply_mv >= 3233u && s.supply_mv <= 3235u);
    assert(s.temp_deci_c > 1090 && s.temp_deci_c < 1110);
    assert(!chip_supply_convert(0u, 4800u, 1500u, 960u, 1208u, &s));
    assert(!chip_supply_convert(7500u, 4800u, UINT16_MAX, 960u, 1208u, &s));
    assert(!chip_supply_convert(7500u, 4800u, 1500u, 1208u, 1208u, &s));
    /* power-up sets the brown-out and pin flags too, a brown-out not the power-up flag */
    assert(chip_reset_reason(0x0Eu) == CHIP_RESET_POWER_UP);
    assert(chip_reset_reason(0x06u) == CHIP_RESET_BROWN_OUT);
    assert(chip_reset_reason(0x24u) == CHIP_RESET_WATCHDOG);
    assert(chip_reset_reason(0x14u) == CHIP_RESET_SOFTWARE);
    assert(chip_reset_reason(0x04u) == CHIP_RESET_PIN);
    assert(chip_reset_reason(0u) == CHIP_RESET_UNKNOWN);
}

int main(void)
{
    test_supply_frames();
    test_processor_supply();
    test_weakest_cell();
    test_not_known();
    test_frame();
    test_chip_reset_frame();
    test_problem_log_frames();
    puts("PASS weakest-cell charge, 0x6C1 to 0x6C6 frame bytes, processor supply");
    return 0;
}
