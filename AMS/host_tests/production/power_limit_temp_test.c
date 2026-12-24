/*
 * power_limit_temp_test.c
 * @author Mahad Faisal* (current implementation, 2026)
 *
 * The power limit of a healthy pack must not drop to 0 A because the cells are
 * cool or warm, or because the estimator skipped one reading.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "logic/estimator/ams_estimator_lut.h"
#include "logic/power_limit/ams_power_state.h"

static unsigned failures;
#define CHECK(x) do { if(!(x)){fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x); failures++;} }while(0)

static ams_measurement_snapshot_t meas;
static ams_estimator_t est;
static ams_power_policy_t policy;
static ams_power_state_t state;

/* A rested, healthy pack at one temperature, stepped by the real estimator. */
static void pack_at(float temp_c)
{
    memset(&meas, 0, sizeof(meas));
    memset(&policy, 0, sizeof(policy));
    ams_estimator_init_default(&est);
    ams_power_state_init(&state);
    meas.validity_flags = AMS_MEAS_VALID_VOLTAGE | AMS_MEAS_VALID_TEMPERATURE |
                          AMS_MEAS_VALID_CURRENT | AMS_MEAS_BALANCE_RECOVERED;
    meas.current.valid = meas.current.calibration_record_confident = true;
    meas.current.calibration_id = 1u;
    meas.current.uncertainty_mA = 500u;
    const float cell_v = ams_p42a_ocv_v(0.7f, temp_c);
    for(uint8_t s = 0u; s < AMS_SOP_SEGMENTS; s++)
    {
        meas.cell_usable_mask[s] = AMS_SOP_FULL_CELL_MASK;
        meas.temp_usable_mask[s] = 0x00FFFFFFu;
        for(uint8_t c = 0u; c < AMS_SOP_CELLS_PER_SEGMENT; c++)
            meas.cell_mv[s][c] = (uint16_t)lroundf(cell_v * 1000.0f);
        for(uint8_t t = 0u; t < NTEMPS; t++)
            meas.temp_deci_c[s][t] = (int16_t)lroundf(temp_c * 10.0f);
        ams_ekf_instance_t *e = &est.inst[s];
        e->soc = 0.7f;
        e->p_soc = 1.0e-5f;
        e->p_vp1 = e->p_vp2 = 1.0e-7f;
        e->p_r0 = 1.0e-7f;
        e->acquisition.state = AMS_EKF_ACQ_COMPLETE;
        e->acquisition.anchor_count = 1u;
    }
    policy.operating_mode = AMS_SOP_MODE_DRIVE;
    policy.discharge_authorized = policy.current_calibrated = 1u;
    policy.current_polarity_validated = policy.fuse_model_validated = 1u;
}

static void step(uint32_t now_ms, float temp_c, float volts_off)
{
    for(uint8_t s = 0u; s < AMS_SOP_SEGMENTS; s++)
        (void)ams_ekf_step_aligned(&est.inst[s], 0.0f, 0.0f,
            AMS_SOP_CELLS_PER_SEGMENT * (ams_p42a_ocv_v(0.7f, temp_c) + volts_off),
            temp_c, 0.1f, false, false, NULL);
    ams_estimator_refresh_summary(&est, AMS_ESTIMATOR_INPUT_HARDWARE, now_ms);
    meas.sequence++;
    meas.publication_tick = meas.voltage_complete_tick = now_ms;
    (void)ams_power_state_update(&state, &meas, &est, &policy, now_ms, 0.1f);
}

/* Estimator, SoP, SoH and strategy all take the cell capacity and parallel
 * count from ams_pack_config.h. Exact compares: a rounding change must show. */
static void check_pack_constants(void)
{
    ams_ekf_config_t ekf;
    ams_sop_config_t sop;
    ams_soh_config_t soh;
    ams_power_strategy_config_t strategy;
    CHECK(AMS_PACK_CAPACITY_AH == 25.2f);
    ams_ekf_make_pack_config(&ekf);
    CHECK(ekf.cell_capacity_Ah == 4.2f && ekf.parallel_cell_count == 6.0f);
    ams_ekf_make_segment_config(&ekf, 0u);
    CHECK(ekf.cell_capacity_Ah == 4.2f && ekf.parallel_cell_count == 6.0f);
    ams_sop_default_config(&sop);
    CHECK(sop.cell_capacity_ah == (float)AMS_PACK_CELL_CAPACITY_AH);
    CHECK(sop.parallel_cells == (float)AMS_PACK_PARALLEL_CELLS);
    CHECK(sop.soc_recovery_charge_as == 453.6f);
    ams_soh_default_config(&soh);
    CHECK(soh.nominal_pack_capacity_ah == AMS_PACK_CAPACITY_AH);
    ams_power_strategy_default_config(&strategy);
    CHECK(strategy.cells_per_segment == 90.0f);
    puts("PASS estimator, SoP, SoH and strategy use the pack config constants");
}

int main(void)
{
    check_pack_constants();
    /* No cutoff at 5 C or 40 C, and a ramp from 47 C to 0 A at 52 C. */
    float last = -1.0f;
    for(int deci_c = -80; deci_c <= 540; deci_c += 5)
    {
        const float temp_c = (float)deci_c / 10.0f;
        pack_at(temp_c);
        for(uint8_t s = 0u; s < AMS_SOP_SEGMENTS; s++) est.inst[s].t_core_C = temp_c; /* settled */
        uint32_t now = 0u;
        for(unsigned k = 0u; k < 30u; k++) step(now += 100u, temp_c, 0.0f);
        const float limit = state.raw_result.discharge_current_a[1];
        if(deci_c % 50 == 0) printf("%5.1f C: 1 s limit %5.1f A\n", (double)temp_c, (double)limit);
        if(temp_c <= 47.0f) CHECK(limit > 20.0f);
        if(temp_c >= 10.0f && temp_c <= 47.0f) CHECK(limit > 79.0f);
        if(temp_c > 48.0f && temp_c < 51.0f) CHECK(limit > 10.0f && limit < 70.0f);
        if(temp_c > 52.0f) CHECK(limit <= 0.01f);
        if(last >= 0.0f) CHECK(fabsf(limit - last) < 10.0f);
        last = limit;
    }
    puts("PASS power limit has no cutoff at 5 C or 40 C and ramps from 47 C to 52 C");

    /* Cold cells are above 40 mOhm: the estimate must reach the table value. */
    pack_at(-10.0f);
    step(100u, -10.0f, 0.0f);
    CHECK(fabsf(est.inst[0].t_core_C + 10.0f) < 0.5f); /* starts at the measured temperature */
    CHECK(ams_p42a_r0_ohm(0.7f, -10.0f) > 0.045f);
    CHECK(fabsf(est.inst[0].r0_ohm - ams_p42a_r0_ohm(0.7f, -10.0f)) < 0.003f);
    /* A second estimator does not inherit the cold one's resistance. */
    pack_at(25.0f);
    step(100u, 25.0f, 0.0f); step(200u, 25.0f, 0.0f);
    CHECK(fabsf(est.inst[0].r0_ohm - ams_p42a_r0_ohm(0.7f, 25.0f)) < 0.002f);
    puts("PASS resistance follows temperature and is not clipped when cold");

    /* Resistance uncertainty stays at its starting value in gentle running. */
    pack_at(25.0f);
    est.inst[0].p_r0 = 1.0e-4f;
    for(unsigned k = 1u; k <= 3000u; k++) step(k * 100u, 25.0f, 0.0f);
    CHECK(est.inst[0].p_r0 <= 1.0001e-4f);
    puts("PASS resistance uncertainty does not grow at low current");

    /* A skipped voltage reading keeps the limit; more than 1 s of them does not. */
    pack_at(25.0f);
    uint32_t now = 0u;
    for(unsigned k = 0u; k < 100u; k++) step(now += 100u, 25.0f, 0.0f);
    const float before = state.published_result.discharge_current_a[1];
    CHECK(before > 60.0f);
    for(unsigned k = 1u; k <= 15u; k++)
    {
        step(now += 100u, 25.0f, 0.2f);
        CHECK((est.fault_flags & AMS_EKF_FAULT_INNOVATION_REJECT) != 0u);
        const float limit = state.published_result.discharge_current_a[1];
        if(k <= 10u) CHECK(limit > 0.0f); else CHECK(limit <= 0.0f);
    }
    puts("PASS skipped voltage readings are allowed for 1 s, then the limit drops");
    if(failures){fprintf(stderr,"%u failures\n",failures);return 1;}
    puts("PASS power limit over temperature and skipped readings");
    return 0;
}
