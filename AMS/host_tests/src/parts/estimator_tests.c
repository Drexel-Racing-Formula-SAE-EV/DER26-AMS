/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: measurement epochs, state of charge estimator, tuning messages and HIL input.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

static float estimator_expected_voltage(const ams_ekf_config_t *cfg, float soc, float current_A, float temp_C, float r0_ohm){
    float i_cell = current_A / cfg->parallel_cell_count;
    return (float)cfg->series_group_count * (ams_p42a_ocv_v(soc, temp_C) - (r0_ohm * i_cell));
}

static void test_measurement_epoch_contract(void)
{
    ams_current_window_accumulator_t current_acc;
    ams_current_window_t completed;

    ams_current_window_init(&current_acc, 0u);
    ams_current_window_update(&current_acc,
                              10u,
                              10.0f,
                              9.0f,
                              true,
                              true,
                              42u);
    ams_current_window_update(&current_acc,
                              30u,
                              20.0f,
                              19.0f,
                              true,
                              true,
                              42u);
    CHECK(ams_current_window_rotate(&current_acc, 50u, &completed));
    CHECK(completed.valid);
    CHECK(completed.sample_count == 2u);
    CHECK(completed.invalid_sample_count == 0u);
    CHECK(fabs(completed.charge_As - 0.8) < 1.0e-9);
    CHECK(fabs(completed.total_charge_As - 0.8) < 1.0e-9);
    CHECK(fabsf(completed.average_A - 16.0f) < 1.0e-5f);
    CHECK(fabsf(completed.latest_A - 20.0f) < 1.0e-5f);
    CHECK(fabsf(completed.filtered_A - 19.0f) < 1.0e-5f);
    CHECK(completed.calibration_record_confident);
    CHECK(completed.calibration_id == 42u);

    /* The held sample from the previous boundary used record 42. A new
     * record inside this epoch must reject resistance-SoH confidence without
     * invalidating otherwise coherent current integration. */
    ams_current_window_update(&current_acc,
                              70u,
                              20.0f,
                              20.0f,
                              true,
                              true,
                              43u);
    CHECK(ams_current_window_rotate(&current_acc, 100u, &completed));
    CHECK(fabs(completed.charge_As - 1.0) < 1.0e-9);
    CHECK(fabs(completed.total_charge_As - 1.8) < 1.0e-9);
    CHECK(!completed.calibration_record_confident);
    CHECK(completed.calibration_id == 0u);

    ams_current_window_update(&current_acc,
                              110u,
                              NAN,
                              NAN,
                              false,
                              false,
                              0u);
    CHECK(!ams_current_window_rotate(&current_acc, 120u, &completed));
    CHECK(completed.invalid_sample_count > 0u);
    CHECK(completed.total_invalid_sample_count > 0u);

    /* Tick arithmetic remains valid across the 32-bit RTOS tick wrap. */
    ams_current_window_init(&current_acc, UINT32_MAX - 20u);
    ams_current_window_update(&current_acc,
                              UINT32_MAX - 10u,
                              4.0f,
                              4.0f,
                              true,
                              true,
                              7u);
    ams_current_window_update(&current_acc,
                              5u,
                              4.0f,
                              4.0f,
                              true,
                              true,
                              7u);
    CHECK(ams_current_window_rotate(&current_acc, 20u, &completed));
    CHECK(fabs(completed.charge_As - 0.164) < 1.0e-9);

    /* Current-window sequences use the same nonzero rollover convention as
     * published measurement epochs. */
    ams_current_window_init(&current_acc, 0u);
    current_acc.next_sequence = UINT32_MAX - 1u;
    ams_current_window_update(&current_acc,
                              10u,
                              1.0f,
                              1.0f,
                              true,
                              true,
                              9u);
    CHECK(ams_current_window_rotate(&current_acc, 20u, &completed));
    CHECK(completed.sequence == UINT32_MAX);
    ams_current_window_update(&current_acc,
                              30u,
                              1.0f,
                              1.0f,
                              true,
                              true,
                              9u);
    CHECK(ams_current_window_rotate(&current_acc, 40u, &completed));
    CHECK(completed.sequence == 1u);

    ams_measurement_store_t store;
    ams_measurement_store_init(&store);
    ams_measurement_snapshot_t *write =
        ams_measurement_store_begin_write(&store);
    CHECK(write != NULL);
    ams_measurement_snapshot_prepare(write,
                                     NULL,
                                     &completed,
                                     1u,
                                     2u,
                                     3u,
                                     NULL,
                                     0u,
                                     AMS_MEAS_VALID_CURRENT);
    CHECK(ams_measurement_store_publish(&store, write) == 1u);
    ams_measurement_snapshot_t copied;
    CHECK(ams_measurement_store_copy_latest(&store, &copied));
    CHECK(copied.sequence == 1u);
    CHECK(copied.voltage_complete_tick == 2u);
    CHECK(copied.current.total_invalid_sample_count ==
          completed.total_invalid_sample_count);
    CHECK(store.reader_count[0] == 0u);
    CHECK(store.reader_count[1] == 0u);

    /* A pinned inactive buffer is never overwritten.  The producer drops one
     * publication attempt and can resume once that reader releases it. */
    uint8_t inactive = (uint8_t)(store.published_index ^ 1u);
    store.reader_count[inactive] = 1u;
    CHECK(ams_measurement_store_begin_write(&store) == NULL);
    CHECK(store.publication_drop_count == 1u);
    store.reader_count[inactive] = 0u;
    write = ams_measurement_store_begin_write(&store);
    CHECK(write == &store.buffer[inactive]);
    ams_measurement_snapshot_prepare(write,
                                     NULL,
                                     &completed,
                                     4u,
                                     5u,
                                     6u,
                                     NULL,
                                     0u,
                                     AMS_MEAS_VALID_CURRENT);
    CHECK(ams_measurement_store_publish(&store, write) == 3u);
    CHECK(ams_measurement_store_copy_latest(&store, &copied));
    CHECK(copied.sequence == 3u);
    CHECK(copied.voltage_complete_tick == 5u);

    /* Sequence zero is reserved for "never published". Rollover skips it
     * while preserving a visible forward epoch on the next publication. */
    ams_measurement_store_t wrap_store;
    ams_measurement_store_init(&wrap_store);
    wrap_store.next_sequence = UINT32_MAX - 1u;
    write = ams_measurement_store_begin_write(&wrap_store);
    CHECK(write != NULL);
    ams_measurement_snapshot_prepare(write,
                                     NULL,
                                     &completed,
                                     10u,
                                     11u,
                                     12u,
                                     NULL,
                                     0u,
                                     AMS_MEAS_VALID_CURRENT);
    CHECK(ams_measurement_store_publish(&wrap_store, write) == UINT32_MAX);
    write = ams_measurement_store_begin_write(&wrap_store);
    CHECK(write != NULL);
    ams_measurement_snapshot_prepare(write,
                                     NULL,
                                     &completed,
                                     13u,
                                     14u,
                                     15u,
                                     NULL,
                                     0u,
                                     AMS_MEAS_VALID_CURRENT);
    CHECK(ams_measurement_store_publish(&wrap_store, write) == 1u);
}

static void test_estimator_ra8m1_architecture_parity(void){
    /*
     * This guards the intended match to the working RA8M1 physics-only DAEKF:
     * 3-state inner EKF, scalar outer R0 adaptation, adaptive R, feed-forward
     * thermal observer, LUT OCV/R0/C1/tau1, and fixed R2/C2 slow branch.
     */
    CHECK(fabsf(AMS_EKF_INV_C2 - 8.3333333e-5f) < 1.0e-10f);
    CHECK(fabsf(AMS_EKF_INV_TAU2 - 2.08333333e-2f) < 1.0e-8f);
    CHECK(fabsf(AMS_EKF_INV_R2 - 250.0f) < 1.0e-4f);
    CHECK(fabsf(AMS_EKF_INV_CC - 1.81818176e-2f) < 1.0e-8f);
    CHECK(fabsf(AMS_EKF_INV_RCS - 6.66666687e-1f) < 1.0e-7f);
    CHECK(fabsf(AMS_EKF_R0_MIN_OHM - 0.005f) < 1.0e-8f);
    CHECK(fabsf(AMS_EKF_R0_MAX_OHM - 0.100f) < 1.0e-8f);

    ams_ekf_config_t cfg;
    ams_ekf_make_pack_config(&cfg);
    cfg.r0_init_ohm = 0.20f;
    ams_ekf_instance_t ekf;
    ams_ekf_init(&ekf, &cfg);
    CHECK(fabsf(ekf.r0_ohm - 0.100f) < 1.0e-7f);

    ams_estimator_t estimator;
    ams_estimator_init_default(&estimator);
    estimator.cc_step_count = UINT32_MAX;
    CHECK(ams_estimator_cc_apply_charge(&estimator, 1.0));
    CHECK(estimator.cc_step_count == UINT32_MAX);

    cfg.r0_init_ohm = 0.0147f;
    cfg.soc_init = 1.0f;
    ams_ekf_init(&ekf, &cfg);

    float v_nom = (float)cfg.series_group_count *
                  (ams_p42a_ocv_v(ekf.soc, 25.0f) - (ekf.r0_ohm * 0.0f));
    CHECK(ams_ekf_step(&ekf, 0.0f, v_nom, 25.0f, 0.1f));
    CHECK(ekf.valid == 1u);
    CHECK(ekf.soc >= 0.0f && ekf.soc <= 1.0f);
    CHECK(isfinite(ekf.vp1_V));
    CHECK(isfinite(ekf.vp2_V));
    CHECK(isfinite(ekf.r_meas_V2));
    CHECK(isfinite(ekf.t_core_C));
}

static void test_estimator_lut_and_config_matrix(void){
    float prev_ocv = ams_p42a_ocv_v(0.0f, 25.0f);
    CHECK(isfinite(prev_ocv));
    for(int k=1; k<=100; k++){
        float soc = (float)k / 100.0f;
        float ocv = ams_p42a_ocv_v(soc, 25.0f);
        CHECK(isfinite(ocv));
        CHECK(ocv >= prev_ocv - 0.001f);
        prev_ocv = ocv;
    }
    CHECK(ams_p42a_r0_ohm(0.5f, 25.0f) > 0.005f);
    CHECK(ams_p42a_r0_ohm(0.5f, 25.0f) < 0.050f);
    CHECK(ams_p42a_inv_c1(0.5f, 25.0f) > 0.0f);
    CHECK(ams_p42a_neg_inv_tau1(0.5f, 25.0f) < 0.0f);
    CHECK(ams_p42a_inv_r1_from_luts(0.0f, -0.1f) >= 0.0f);

    ams_estimator_t est;
    memset(&est, 0xA5, sizeof(est));
    ams_estimator_init_default(&est);
    CHECK(est.enabled == 1u);
    CHECK(est.instance_count == 1u);
    CHECK(est.inst[0].cfg.first_series_group == 0u);
    CHECK(est.inst[0].cfg.series_group_count == 75u);

    est.fault_flags = AMS_EKF_FAULT_BAD_TEMP;
    CHECK(ams_estimator_configure_segments(&est));
    CHECK(est.fault_flags == AMS_EKF_FAULT_NONE);
    CHECK(est.instance_count == 5u);
    for(uint8_t i=0; i<5u; i++){
        CHECK(est.inst[i].cfg.first_series_group == (uint16_t)(15u * i));
        CHECK(est.inst[i].cfg.series_group_count == 15u);
        CHECK(est.inst[i].fault_flags == AMS_EKF_FAULT_NONE);
    }

    CHECK(ams_estimator_configure_even_split(&est, 10u));
    CHECK(est.instance_count == 10u);
    uint16_t first = 0u;
    for(uint8_t i=0; i<10u; i++){
        uint16_t expected_count = (i < 5u) ? 8u : 7u;
        CHECK(est.inst[i].cfg.first_series_group == first);
        CHECK(est.inst[i].cfg.series_group_count == expected_count);
        first = (uint16_t)(first + expected_count);
    }
    CHECK(first == 75u);
    CHECK(!ams_estimator_configure_even_split(&est, 0u));
    CHECK(!ams_estimator_configure_even_split(&est, 11u));

    ams_ekf_config_t bad;
    ams_ekf_make_segment_config(&bad, 5u);
    ams_ekf_instance_t ekf;
    ams_ekf_init(&ekf, &bad);
    CHECK((ekf.fault_flags & AMS_EKF_FAULT_BAD_CONFIG) != 0u);
}

static void test_estimator_step_faults_and_scalability(void){
    ams_ekf_config_t cfg;
    ams_ekf_instance_t ekf;
    ams_ekf_make_pack_config(&cfg);
    cfg.soc_init = 0.80f;
    ams_ekf_init(&ekf, &cfg);
    float v_nom = estimator_expected_voltage(&cfg, ekf.soc, 0.0f, 25.0f, ekf.r0_ohm);
    CHECK(ams_ekf_step(&ekf, 0.0f, v_nom, 25.0f, 0.1f));
    CHECK(ekf.valid == 1u);
    CHECK(ekf.soc > 0.0f && ekf.soc <= 1.0f);
    CHECK(isfinite(ekf.v_pred_V));

    CHECK(!ams_ekf_step(&ekf, NAN, v_nom, 25.0f, 0.1f));
    CHECK((ekf.fault_flags & AMS_EKF_FAULT_BAD_INPUT) != 0u);
    CHECK(!ams_ekf_step(&ekf, 0.0f, 10.0f, 25.0f, 0.1f));
    CHECK((ekf.fault_flags & AMS_EKF_FAULT_BAD_VOLTAGE) != 0u);
    CHECK(!ams_ekf_step(&ekf, 2000.0f, v_nom, 25.0f, 0.1f));
    CHECK((ekf.fault_flags & AMS_EKF_FAULT_BAD_CURRENT) != 0u);
    CHECK(!ams_ekf_step(&ekf, 0.0f, v_nom, 130.0f, 0.1f));
    CHECK((ekf.fault_flags & AMS_EKF_FAULT_BAD_TEMP) != 0u);

    ams_ekf_init(&ekf, &cfg);
    for(int k=0; k<200; k++){
        float v = estimator_expected_voltage(&cfg, ekf.soc, 25.0f, 25.0f, ekf.r0_ohm);
        CHECK(ams_ekf_step(&ekf, 25.0f, v, 25.0f, (k % 3 == 0) ? NAN : 0.1f));
        CHECK(isfinite(ekf.soc));
        CHECK(isfinite(ekf.r0_ohm));
        CHECK(isfinite(ekf.t_core_C));
        CHECK(ekf.r0_ohm >= 0.005f && ekf.r0_ohm <= 0.040f);
    }
    CHECK(ekf.step_count == 200u);
    CHECK(ekf.soc >= 0.0f && ekf.soc <= 1.0f);

    ams_estimator_t est;
    ams_estimator_init_default(&est);
    CHECK(ams_estimator_configure_even_split(&est, 10u));
    for(uint8_t i=0; i<est.instance_count; i++){
        ams_ekf_instance_t *inst = &est.inst[i];
        float vv = estimator_expected_voltage(&inst->cfg, inst->soc, 10.0f, 25.0f, inst->r0_ohm);
        CHECK(ams_ekf_step(inst, 10.0f, vv, 25.0f, 0.1f));
        CHECK(inst->valid == 1u);
    }
    for(uint8_t i=0; i<est.instance_count; i++){
        est.inst[i].soc = 0.50f + 0.01f * (float)i;
        est.inst[i].r0_ohm = 0.010f + 0.001f * (float)i;
        est.inst[i].t_core_C = 20.0f + (float)i;
        est.inst[i].v_pred_V = (float)est.inst[i].cfg.series_group_count * 3.7f;
        est.inst[i].innovation_V = 0.1f * (float)i;
        est.inst[i].valid = 1u;
    }
    est.inst[6].fault_flags = AMS_EKF_FAULT_BAD_TEMP;
    ams_estimator_refresh_summary(&est, AMS_ESTIMATOR_INPUT_HARDWARE, 999u);
    CHECK((est.fault_flags & AMS_EKF_FAULT_BAD_TEMP) != 0u);
    CHECK(est.pack_soc > 0.50f && est.pack_soc < 0.60f);
    CHECK(est.representative_cell_r0_ohm > 0.010f &&
          est.representative_cell_r0_ohm < 0.020f);
    CHECK(fabsf(est.pack_r0_ohm - est.representative_cell_r0_ohm) < 1.0e-8f);
    CHECK(fabsf(est.estimated_pack_r0_ohm -
                (est.representative_cell_r0_ohm * 75.0f / 6.0f)) < 1.0e-6f);
    CHECK(fabsf(est.pack_v_pred_V - 277.5f) < 0.5f);
    CHECK(est.pack_innovation_V > 4.0f && est.pack_innovation_V < 5.0f);
}

static void test_estimator_epoch_sequence_and_timing(void)
{
    init_fake_app();
    fake_tick = 100u;
    fill_nominal_pack(&app, 3.90f);
    ams_estimator_init_default(&app.estimator);

    const uint32_t good_flags =
        AMS_MEAS_VALID_VOLTAGE | AMS_MEAS_VALID_TEMPERATURE |
        AMS_MEAS_VALID_CURRENT | AMS_MEAS_BALANCE_RECOVERED;
    (void)host_publish_measurement_snapshot(&app, 100u, 10.0f, good_flags);
    CHECK(estimator_task_update(&app, 100u, 0.1f));
    CHECK(app.estimator.inst[0].step_count == 1u);
    CHECK(app.estimator.last_consumed_measurement_sequence == 1u);
    float cc_after_first = app.estimator.cc_soc;

    CHECK(estimator_task_update(&app, 150u, 0.05f));
    CHECK(app.estimator.inst[0].step_count == 1u);
    CHECK(app.estimator.cc_soc == cc_after_first);
    CHECK(app.estimator.repeated_measurement_count == 1u);

    uint32_t steps_before_stale = app.estimator.inst[0].step_count;
    CHECK(!estimator_task_update(&app, 601u, 0.1f));
    CHECK(app.estimator.inst[0].step_count == steps_before_stale);
    CHECK((app.estimator.fault_flags & AMS_EKF_FAULT_STALE_INPUT) != 0u);

    /* Reinitialize after the deliberate stale-time jump so the remainder of
     * this deterministic sequence keeps monotonic test time. */
    init_fake_app();
    fake_tick = 100u;
    fill_nominal_pack(&app, 3.90f);
    ams_estimator_init_default(&app.estimator);
    (void)host_publish_measurement_snapshot(&app, 100u, 10.0f, good_flags);
    CHECK(estimator_task_update(&app, 100u, 0.1f));

    (void)host_publish_measurement_snapshot(&app, 200u, 20.0f, good_flags);
    (void)host_publish_measurement_snapshot(&app, 300u, 30.0f, good_flags);
    CHECK(estimator_task_update(&app, 300u, 0.1f));
    CHECK(app.estimator.missed_measurement_count == 1u);
    CHECK(app.estimator.inst[0].step_count == 2u);
    CHECK(fabsf(app.estimator.inst[0].last_i_pack_A - 25.0f) < 1.0e-4f);
    CHECK(app.estimator.inst[0].last_voltage_sample_current_A == 30.0f);

    uint32_t steps_before_bad_time = app.estimator.inst[0].step_count;
    (void)host_publish_measurement_snapshot(&app, 300u, 30.0f, good_flags);
    CHECK(!estimator_task_update(&app, 301u, 0.1f));
    CHECK(app.estimator.inst[0].step_count == steps_before_bad_time);
    CHECK(app.estimator.epoch_timing_fault_count == 1u);
    CHECK((app.estimator.fault_flags & AMS_EKF_FAULT_EPOCH_TIMING) != 0u);

    /* An invalid skipped current interval cannot be hidden by a later valid
     * window and then retroactively integrated into coulomb count. */
    init_fake_app();
    fake_tick = 100u;
    fill_nominal_pack(&app, 3.90f);
    ams_estimator_init_default(&app.estimator);
    (void)host_publish_measurement_snapshot(&app, 100u, 10.0f, good_flags);
    CHECK(estimator_task_update(&app, 100u, 0.1f));
    uint32_t steps_before_gap = app.estimator.inst[0].step_count;
    float cc_before_gap = app.estimator.cc_soc;
    (void)host_publish_measurement_snapshot(
        &app,
        200u,
        0.0f,
        AMS_MEAS_VALID_VOLTAGE | AMS_MEAS_VALID_TEMPERATURE |
        AMS_MEAS_BALANCE_RECOVERED);
    (void)host_publish_measurement_snapshot(&app, 300u, 10.0f, good_flags);
    CHECK(!estimator_task_update(&app, 300u, 0.1f));
    CHECK(app.estimator.inst[0].step_count == steps_before_gap);
    CHECK(app.estimator.cc_soc == cc_before_gap);

    /* Voltage-epoch timing uses unsigned wrap-safe subtraction. */
    init_fake_app();
    fake_tick = UINT32_MAX - 49u;
    fill_nominal_pack(&app, 3.90f);
    ams_estimator_init_default(&app.estimator);
    (void)host_publish_measurement_snapshot(&app,
                                            UINT32_MAX - 49u,
                                            0.0f,
                                            good_flags);
    CHECK(estimator_task_update(&app, UINT32_MAX - 49u, 0.1f));
    (void)host_publish_measurement_snapshot(&app, 50u, 0.0f, good_flags);
    CHECK(estimator_task_update(&app, 50u, 0.1f));
    CHECK(app.estimator.epoch_timing_fault_count == 0u);
}

static void test_estimator_model_domain_flags(void)
{
    ams_estimator_t est;
    ams_estimator_init_default(&est);
    ams_ekf_instance_t *inst = &est.inst[0];
    inst->t_core_C = 0.0f;
    float v_low = estimator_expected_voltage(&inst->cfg,
                                             inst->soc,
                                             0.0f,
                                             5.0f,
                                             inst->r0_ohm);
    CHECK(ams_ekf_step(inst, 0.0f, v_low, 0.0f, 0.1f));
    ams_estimator_refresh_summary(&est, AMS_ESTIMATOR_INPUT_HARDWARE, 1u);
    CHECK((est.model_domain_flags & AMS_EKF_MODEL_DOMAIN_TEMP_LOW) != 0u);
    CHECK((ams_estimator_status_flags(&est) & AMS_EKF_FLAG_MODEL_CLAMPED) != 0u);

    inst->t_core_C = 45.0f;
    float v_high = estimator_expected_voltage(&inst->cfg,
                                              inst->soc,
                                              0.0f,
                                              40.0f,
                                              inst->r0_ohm);
    CHECK(ams_ekf_step(inst, 0.0f, v_high, 45.0f, 0.1f));
    ams_estimator_refresh_summary(&est, AMS_ESTIMATOR_INPUT_HARDWARE, 2u);
    CHECK((est.model_domain_flags & AMS_EKF_MODEL_DOMAIN_TEMP_HIGH) != 0u);
}

static void test_hil_parser_edge_cases(void){
    static CAN_HandleTypeDef hcan;
    init_fake_app(); app.board.canbus.hcan = &hcan;
    memset(&fake_rx_hdr, 0, sizeof(fake_rx_hdr));
    memset(fake_rx_data, 0xFF, sizeof(fake_rx_data));

    fake_rx_hdr.IDE = CAN_ID_EXT; fake_rx_hdr.ExtId = AMS_HIL_CAN_ID_MEAS; fake_rx_hdr.DLC = 8;
    (void)host_receive_can_frame(&hcan);
    CHECK(app.hil.meas.fresh == 0u);

    fake_rx_hdr.IDE = CAN_ID_STD; fake_rx_hdr.StdId = AMS_HIL_CAN_ID_MEAS; fake_rx_hdr.DLC = 6;
    (void)host_receive_can_frame(&hcan);
    CHECK(app.hil.meas.fresh == 0u);

    fake_rx_hdr.DLC = 8;
    fake_rx_data[0]=0x7B; fake_rx_data[1]=0x00; /* 314.88 V at 10 mV/count */
    fake_rx_data[2]=0xFF; fake_rx_data[3]=0x38; /* -2.00 A at 10 mA/count */
    fake_rx_data[4]=0x09; fake_rx_data[5]=0xC4; /* 25.00 C */
    fake_rx_data[6]=3u; fake_tick=44u;
    (void)host_receive_can_frame(&hcan);
    CHECK(app.hil.meas.fresh == 1u);
    CHECK(app.hil.meas.last_rx_tick == 44u);
    CHECK(fabsf(app.hil.meas.v_pack_V - 314.88f) < 0.02f);
    CHECK(fabsf(app.hil.meas.i_pack_A + 2.00f) < 0.02f);

    fake_rx_hdr.StdId = AMS_HIL_CAN_ID_SUMMARY; fake_rx_hdr.DLC = 8;
    fake_rx_data[0]=0x0E; fake_rx_data[1]=0x10; /* 3.600 V */
    fake_rx_data[2]=0x10; fake_rx_data[3]=0x04; /* 4.100 V */
    fake_rx_data[4]=0x0A; fake_rx_data[5]=0x28; /* 26.00 C */
    fake_rx_data[6]=0x09; fake_rx_data[7]=0xC4; /* 25.00 C */
    fake_tick=55u;
    (void)host_receive_can_frame(&hcan);
    CHECK(app.hil.summary.fresh == 1u);
    CHECK(app.hil.summary.last_rx_tick == 55u);
    CHECK(fabsf(app.hil.summary.v_min_V - 3.600f) < 0.002f);
    CHECK(fabsf(app.hil.summary.v_max_V - 4.100f) < 0.002f);
    CHECK(fabsf(app.hil.summary.t_max_C - 26.0f) < 0.02f);
}

static void test_estimator_task_hil_and_hardware_paths(void){
    static CAN_HandleTypeDef hcan;

    init_fake_app(); fake_tick = 100u; fill_nominal_pack(&app, 3.90f); app.board.canbus.hcan = &hcan;
    sil_make_measurement_gates_ready(&app);
    app.current = 0.0f; app.avg_temp = 25.0f;
    (void)host_publish_measurement_snapshot(
        &app,
        fake_tick,
        0.0f,
        AMS_MEAS_VALID_VOLTAGE | AMS_MEAS_VALID_TEMPERATURE |
        AMS_MEAS_VALID_CURRENT | AMS_MEAS_BALANCE_RECOVERED);
    run_one_estimator_task_iteration(&app);
    CHECK(app.estimator.input_source == AMS_ESTIMATOR_INPUT_HARDWARE);
    CHECK(app.estimator.inst[0].valid == 1u);
    CHECK(app.estimator_fault == false);
    CHECK(app.estimator.pack_soc >= 0.0f && app.estimator.pack_soc <= 1.0f);
    CHECK(app.estimator.resistance_soh[0].accepted_count == 0u);
    CHECK(app.estimator.resistance_soh[0].rejected_count == 1u);
    CHECK(app.estimator.resistance_soh[0].reject_current_calibration_count == 1u);
    CHECK((app.estimator.resistance_soh[0].status_flags &
           AMS_SOH_STATUS_ADVISORY_VALID) == 0u);

    init_fake_app(); app.board.canbus.hcan = &hcan;
    app.hil.meas.fresh = 1u;
    app.hil.meas.last_rx_tick = 1000u;
    app.hil.meas.v_pack_V = 310.0f;
    app.hil.meas.i_pack_A = -5.0f;
    app.hil.meas.t_surf_C = 24.0f;
    fake_tick = 1100u;
    run_one_estimator_task_iteration(&app);
    CHECK(app.estimator.input_source == AMS_ESTIMATOR_INPUT_HIL_CAN);
    CHECK(app.estimator.inst[0].valid == 1u);
    CHECK((ams_estimator_status_flags(&app.estimator) & AMS_EKF_FLAG_HIL_SOURCE) != 0u);
    CHECK(app.estimator.resistance_soh[0].accepted_count == 0u);
    CHECK(app.estimator.resistance_soh[0].reject_low_current_count == 1u);

    /* A second coherent HIL epoch with known synthetic current calibration,
     * sufficient current, a real step, AND qualified estimator acquisition may
     * update advisory R0. Acquisition gating is intentional production policy;
     * this focused test marks the estimator acquired so it can exercise the
     * downstream R0/SoH advisory acceptance path independently. */
    app.estimator.inst[0].acquisition.state = AMS_EKF_ACQ_COMPLETE;
    app.hil.meas.counter = 1u;
    app.hil.meas.last_rx_tick = 1200u;
    app.hil.meas.i_pack_A = -30.0f;
    app.estimator.inst[0].soc = 0.50f;
    app.estimator.cc_soc = 0.50f;
    app.hil.meas.v_pack_V = estimator_expected_voltage(
        &app.estimator.inst[0].cfg,
        app.estimator.inst[0].soc,
        app.hil.meas.i_pack_A,
        25.0f,
        app.estimator.inst[0].r0_ohm);
    app.hil.meas.t_surf_C = 25.0f;
    CHECK(estimator_task_update(&app, 1200u, 0.1f));
    CHECK(app.estimator.resistance_soh[0].accepted_count == 1u);
    CHECK(app.estimator.resistance_soh[0].last_reject_flags == AMS_SOH_REJECT_NONE);

    sil_prepare_cli_capture();
    CHECK(get_estimator_diag(0, NULL) == 0);
    CHECK(strstr(cli_capture, "R0-SoH ADVISORY") != NULL);
    CHECK(strstr(cli_capture, "accepted:1") != NULL);
    CHECK(strstr(cli_capture, "confidence-bounded") != NULL);

    init_fake_app(); app.board.canbus.hcan = &hcan;
    app.hil.meas.fresh = 1u;
    app.hil.meas.last_rx_tick = 1u;
    app.hil.meas.v_pack_V = 310.0f;
    app.hil.meas.i_pack_A = -5.0f;
    app.hil.meas.t_surf_C = 24.0f;
    fake_tick = 10000u;
    run_one_estimator_task_iteration(&app);
    CHECK(app.estimator.input_source == AMS_ESTIMATOR_INPUT_HARDWARE);
    CHECK(app.estimator.inst[0].valid == 0u);
    CHECK(app.estimator_fault == true);
}

static void test_estimator_rejects_invalid_hardware_inputs(void)
{
    float cc_before;
    uint32_t steps_before;

    init_fake_app();
    fake_tick = 100u;
    fill_nominal_pack(&app, 3.90f);
    sil_make_measurement_gates_ready(&app);
    app.current = 20.0f;
    app.avg_temp = 25.0f;
    ams_estimator_init_default(&app.estimator);
    (void)host_publish_measurement_snapshot(
        &app, 100u, 20.0f,
        AMS_MEAS_VALID_VOLTAGE | AMS_MEAS_VALID_TEMPERATURE |
        AMS_MEAS_VALID_CURRENT | AMS_MEAS_BALANCE_RECOVERED);
    CHECK(estimator_task_update(&app, 100u, 0.1f));
    CHECK(app.estimator.inst[0].valid == 1u);
    cc_before = app.estimator.cc_soc;
    steps_before = app.estimator.inst[0].step_count;

    app.current_valid = false;
    app.current = 500.0f;
    (void)host_publish_measurement_snapshot(
        &app, 200u, 500.0f,
        AMS_MEAS_VALID_VOLTAGE | AMS_MEAS_VALID_TEMPERATURE |
        AMS_MEAS_BALANCE_RECOVERED);
    CHECK(!estimator_task_update(&app, 200u, 0.1f));
    CHECK(app.estimator.cc_soc == cc_before);
    CHECK(app.estimator.inst[0].step_count == steps_before);
    CHECK(app.estimator.inst[0].valid == 0u);
    CHECK((app.estimator.fault_flags & AMS_EKF_FAULT_BAD_INPUT) != 0u);

    /* A valid current may advance coulomb count without an EKF correction,
     * but invalid voltage or temperature must keep the EKF result invalid. */
    app.current_valid = true;
    app.current = 20.0f;
    app.voltage_valid = false;
    /* Global raw-safety validity is intentionally independent from the
     * segment-local estimator path. To test an actually unusable estimator
     * voltage input, clear the per-segment usable masks as well. */
    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        app.acc.usable_voltage_mask[seg] = 0u;
    }
    const float soc_before_missing_voltage = app.estimator.inst[0].soc;
    (void)host_publish_measurement_snapshot(
        &app, 300u, 20.0f,
        AMS_MEAS_VALID_TEMPERATURE | AMS_MEAS_VALID_CURRENT |
        AMS_MEAS_BALANCE_RECOVERED);
    CHECK(!estimator_task_update(&app, 300u, 0.1f));
    CHECK(app.estimator.cc_soc < cc_before);
    CHECK(app.estimator.inst[0].step_count == steps_before);
    CHECK(app.estimator.inst[0].soc < soc_before_missing_voltage);

    /* Restore local voltage data, then make temperature locally unusable. */
    fill_nominal_pack(&app, 3.90f);
    app.voltage_valid = true;
    app.temp_valid = false;
    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        app.acc.usable_temp_mask[seg] = 0u;
    }
    const float soc_before_missing_temp = app.estimator.inst[0].soc;
    (void)host_publish_measurement_snapshot(
        &app, 400u, 20.0f,
        AMS_MEAS_VALID_VOLTAGE | AMS_MEAS_VALID_CURRENT |
        AMS_MEAS_BALANCE_RECOVERED);
    CHECK(!estimator_task_update(&app, 400u, 0.1f));
    CHECK(app.estimator.inst[0].step_count == steps_before);
    CHECK(app.estimator.inst[0].soc < soc_before_missing_temp);

    /* Even a globally marked-valid temperature snapshot is unusable when no
     * actual thermistor or validated aggregate temperature can be collected. */
    app.temp_valid = true;
    app.avg_temp = NAN;
    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        for(uint8_t sensor = 0u; sensor < NTEMPS; sensor++)
        {
            app.acc.smb_ics[seg].temp.raw[sensor] = -1;
        }
        app.acc.usable_temp_mask[seg] = 0u;
    }
    (void)host_publish_measurement_snapshot(
        &app, 500u, 20.0f,
        AMS_MEAS_VALID_VOLTAGE | AMS_MEAS_VALID_TEMPERATURE |
        AMS_MEAS_VALID_CURRENT | AMS_MEAS_BALANCE_RECOVERED);
    CHECK(!estimator_task_update(&app, 500u, 0.1f));
    CHECK(app.estimator.inst[0].step_count == steps_before);

    app.avg_temp = 25.0f;
    fill_nominal_pack(&app, 3.90f);
    (void)host_publish_measurement_snapshot(
        &app, 600u, 20.0f,
        AMS_MEAS_VALID_VOLTAGE | AMS_MEAS_VALID_TEMPERATURE |
        AMS_MEAS_VALID_CURRENT | AMS_MEAS_BALANCE_RECOVERED);
    CHECK(estimator_task_update(&app, 600u, 0.1f));
    CHECK(app.estimator.inst[0].valid == 1u);
    CHECK(app.estimator.inst[0].step_count == (steps_before + 1u));
    CHECK(app.estimator_fault == false);
}

static void test_estimator_status_packet_edges(void){
    static CAN_HandleTypeDef hcan;
    init_fake_app(); app.board.canbus.hcan = &hcan;
    ams_estimator_init_default(&app.estimator);
    tx_count = 0; tx_free_level = 3;
    CHECK(send_estimator_status(&app.board.canbus, &app) == HAL_OK);
    CHECK(tx_count == 1u);
    CHECK(tx_log[0].stdid == AMS_ESTIMATOR_STATUS_CAN_ID);
    CHECK((tx_log[0].data[1] & AMS_EKF_FLAG_VALID) == 0u);
    CHECK((tx_log[0].data[1] & AMS_EKF_FLAG_CC_FALLBACK) != 0u);
    CHECK(word_at(0,1) == 10000u);

    app.estimator.inst[0].valid = 1u;
    app.estimator.inst[0].soc = 0.4567f;
    app.estimator.inst[0].innovation_V = -1.234f;
    app.estimator.inst[0].r0_ohm = 0.01234f;
    app.estimator.input_source = AMS_ESTIMATOR_INPUT_HARDWARE;
    tx_count = 0;
    CHECK(send_estimator_status(&app.board.canbus, &app) == HAL_OK);
    CHECK(tx_count == 1u);
    CHECK(tx_log[0].stdid == AMS_ESTIMATOR_STATUS_CAN_ID);
    CHECK(tx_log[0].data[0] == 0u);
    CHECK((tx_log[0].data[1] & AMS_EKF_FLAG_VALID) != 0u);
    CHECK(word_at(0,1) == 4567u);
    CHECK((int16_t)word_at(0,2) == -1234);
    CHECK(word_at(0,3) == 1234u);

    app.estimator.inst[0].soc = 10.0f;
    app.estimator.inst[0].innovation_V = 1000.0f;
    app.estimator.inst[0].r0_ohm = 10.0f;
    tx_count = 0;
    CHECK(send_estimator_status(&app.board.canbus, &app) == HAL_OK);
    CHECK(word_at(0,1) == 65535u);
    CHECK((int16_t)word_at(0,2) == INT16_MAX);
    CHECK(word_at(0,3) == 65535u);

    /* Passive A/B/C comparison frame: the selected EKF source remains a
     * compile-time choice while all three coherent voltage products are
     * observable for offline evaluation. */
    app.estimator.voltage_compare_sequence = 0x12345678u;
    app.estimator.voltage_raw_valid_mask = 1u;
    app.estimator.voltage_avg8_valid_mask = 1u;
    app.estimator.voltage_iir_valid_mask = 1u;
    app.estimator.voltage_raw_V[0] = 300.000f;
    app.estimator.voltage_avg8_V[0] = 300.012f;
    app.estimator.voltage_iir_V[0] = 299.975f;
    tx_count = 0u;
    CHECK(send_estimator_voltage_compare(&app.board.canbus, &app) == HAL_OK);
    CHECK(tx_count == 1u);
    CHECK(tx_log[0].stdid == AMS_LOGGER_CAN_ID_ESTIMATOR_VOLTAGE_COMPARE);
    CHECK(tx_log[0].data[0] == 0u);
    CHECK((tx_log[0].data[1] & 0x07u) == 0x07u);
    CHECK((tx_log[0].data[1] >> 4u) ==
          (AMS_ESTIMATOR_VOLTAGE_SOURCE & 0x03u));
    CHECK((int16_t)word_at(0,1) == 12);
    CHECK((int16_t)word_at(0,2) == -25);
    CHECK(word_at(0,3) == 0x5678u);

    app.estimator.voltage_avg8_valid_mask = 0u;
    app.estimator.voltage_iir_valid_mask = 0u;
    tx_count = 0u;
    CHECK(send_estimator_voltage_compare(&app.board.canbus, &app) == HAL_OK);
    CHECK((tx_log[0].data[1] & 0x07u) == 0x01u);
    CHECK((int16_t)word_at(0,1) == 0);
    CHECK((int16_t)word_at(0,2) == 0);
}

#if AMS_ENABLE_TUNING_CAN
static void test_estimator_tuning_producer_enabled(void)
{
    init_fake_app();
    ams_measurement_snapshot_t measurement;
    memset(&measurement, 0, sizeof(measurement));
    measurement.sequence = 0xA5u;
    measurement.publication_tick = 100u;
    measurement.current.latest_sample_tick = 100u;
    app.estimator.instance_count = 1u;
    app.tuning_store.published = false;
    app.tuning_store.next_sequence = 9u;

    estimator_publish_tuning_snapshot(&app, &measurement, 125u);
    CHECK(app.tuning_store.published == true);
    CHECK(app.tuning_store.buffer[app.tuning_store.published_index].
          measurement_sequence == 0xA5u);
    CHECK(app.tuning_store.buffer[app.tuning_store.published_index].
          snapshot_sequence == 9u);
}

static void test_passive_tuning_packet_contract(void)
{
    static CAN_HandleTypeDef hcan;
    init_fake_app();
    app.board.canbus.hcan = &hcan;
    ams_tuning_snapshot_t snapshot;
    memset(&snapshot, 0, sizeof(snapshot));
    snapshot.snapshot_sequence = 0x11u;
    snapshot.instance_count = 5u;
    for(uint8_t i = 0u; i < snapshot.instance_count; i++)
    {
        snapshot.segment[i].soc = 0.80f + (0.01f * (float)i);
        snapshot.segment[i].vp1_v = 0.010f * (float)(i + 1u);
        snapshot.segment[i].vp2_v = -0.005f * (float)(i + 1u);
        snapshot.segment[i].measured_v = 55.0f + (float)i;
        snapshot.segment[i].v_pred_v = 54.9f + (float)i;
        snapshot.segment[i].innovation_v = 0.1f;
        snapshot.segment[i].innovation_variance_v2 = 0.25f;
        snapshot.segment[i].p_soc_vp1 = 1.23e-5f;
        snapshot.segment[i].p_soc_vp2 = -2.34e-5f;
        snapshot.segment[i].p_vp1_vp2 = 3.45e-5f;
        snapshot.segment[i].covariance_repair_count = 7u;
        snapshot.segment[i].acquisition_state = AMS_EKF_ACQ_COMPLETE;
        snapshot.segment[i].acquisition_reason =
            AMS_EKF_ACQ_REASON_FIXED_BASIS_ANCHOR;
        snapshot.segment[i].acquisition_sample_count = 21u;
        snapshot.segment[i].acquisition_reject_count = 2u;
        snapshot.segment[i].acquisition_candidate_soc = 0.6123f;
        snapshot.segment[i].valid = 1u;
    }

    tx_count = 0u;
    tx_free_level = 3u;
    CHECK(send_tuning_ekf_fast(&app.board.canbus, &snapshot) == HAL_OK);
    CHECK(tx_count == 10u);
    for(uint8_t i = 0u; i < 5u; i++)
    {
        CHECK(tx_log[2u * i].stdid == AMS_LOGGER_CAN_ID_EKF_STATE);
        CHECK(tx_log[(2u * i) + 1u].stdid == AMS_LOGGER_CAN_ID_EKF_MODEL);
        CHECK(tx_log[2u * i].data[0] == i);
        CHECK(tx_log[2u * i].data[1] == 0x11u);
    }
    CHECK(word_at(0u, 1u) == 8000u);
    CHECK((int16_t)word_at(0u, 2u) == 10);
    CHECK((int16_t)word_at(0u, 3u) == -5);

    tx_count = 0u;
    CHECK(send_tuning_ekf_slow(&app.board.canbus, &snapshot) == HAL_OK);
    CHECK(tx_count == 50u); /* 4 covariance + 2 SoH + 4 context pages, x5 */
    for(uint8_t i = 0u; i < tx_count; i++)
    {
        CHECK(tx_log[i].stdid >= AMS_LOGGER_CAN_ID_EKF_COVARIANCE);
        CHECK(tx_log[i].stdid <= AMS_LOGGER_CAN_ID_EKF_CONTEXT);
    }
    /* Segment 0 covariance page 2 exports exact prior innovation sigma, not
     * the duplicate estimator step. Page 3 carries signed cross terms. */
    CHECK(tx_log[2u].stdid == AMS_LOGGER_CAN_ID_EKF_COVARIANCE);
    CHECK((tx_log[2u].data[1] & 0xC0u) == 0x80u);
    CHECK(word_at(2u, 3u) == 500u);
    CHECK(tx_log[3u].stdid == AMS_LOGGER_CAN_ID_EKF_COVARIANCE);
    CHECK((tx_log[3u].data[1] & 0xC0u) == 0xC0u);
    CHECK((int16_t)word_at(3u, 1u) == 123);
    CHECK((int16_t)word_at(3u, 2u) == -234);
    CHECK((int16_t)word_at(3u, 3u) == 345);
    /* Context page 3 now exposes covariance repair count in place of the
     * redundant low16 segment-step field. */
    CHECK(tx_log[9u].stdid == AMS_LOGGER_CAN_ID_EKF_CONTEXT);
    CHECK((tx_log[9u].data[1] & 0xC0u) == 0xC0u);
    CHECK(word_at(9u, 2u) == 7u);

    tx_count = 0u;
    CHECK(send_tuning_acquisition_meta(&app.board.canbus, &snapshot) == HAL_OK);
    CHECK(tx_count == 5u);
    CHECK(tx_log[0u].stdid == AMS_LOGGER_CAN_ID_TUNING_META);
    CHECK(tx_log[0u].data[0] == 0x80u);
    CHECK(tx_log[0u].data[1] == 0x11u);
    CHECK(tx_log[0u].data[2] == AMS_EKF_ACQ_COMPLETE);
    CHECK(tx_log[0u].data[3] == AMS_EKF_ACQ_REASON_FIXED_BASIS_ANCHOR);
    CHECK(tx_log[0u].data[4] == 21u);
    CHECK(tx_log[0u].data[5] == 2u);
    CHECK(word_at(0u, 3u) == 6123u);

    snapshot.fuse_valid = 1u;
    snapshot.fuse_authority_valid = 0u;
    snapshot.fuse_utilization = 0.25f;
    snapshot.reason_flags = 0xA5C31234u;
    snapshot.fuse_reason_flags = 0xBEEFu;
    snapshot.fuse_typical_melt_time_s = 123.4f;
    snapshot.fuse_usable_melt_time_s = 56.7f;
    snapshot.horizon[0].charge_power_w = -12300.0f;
    tx_count = 0u;
    CHECK(send_tuning_sop_fuse(&app.board.canbus, &snapshot) == HAL_OK);
    /* v3: six records per each of four SoP horizons plus three fuse-state
     * records = 27.  This count is also the CAN-load model's 5 Hz budget. */
    CHECK(tx_count == 27u);
    for(uint8_t i = 0u; i < tx_count; i++)
    {
        CHECK(tx_log[i].stdid >= AMS_LOGGER_CAN_ID_SOP_DISCHARGE);
        CHECK(tx_log[i].stdid <= AMS_LOGGER_CAN_ID_SOP_META);
    }
    /* Horizon 0 SoP-meta frame carries signed charge power and the full 32-bit
     * reason mask.  High reasons must not be truncated to the legacy 16 bits. */
    CHECK(tx_log[4u].stdid == AMS_LOGGER_CAN_ID_SOP_META);
    CHECK((int16_t)word_at(4u, 1u) == -123);
    CHECK(word_at(4u, 2u) == 0xA5C3u);
    CHECK(word_at(4u, 3u) == 0x1234u);
    /* Final fuse-state page carries full fuse reasons and both melt-time
     * reconstructions used for offline tuning. */
    CHECK(tx_log[26u].stdid == AMS_LOGGER_CAN_ID_FUSE_STATE);
    CHECK(tx_log[26u].data[0] == 2u);
    CHECK(word_at(26u, 1u) == 0xBEEFu);
    CHECK(word_at(26u, 2u) == 1234u);
    CHECK(word_at(26u, 3u) == 567u);

    /* Runtime degradation is a one-way telemetry-only latch. */
    app.board.canbus.tx_scheduler.protected_deadline_miss = 1u;
    canbus_tuning_health_guard(&app, &app.board.canbus);
    CHECK(app.can_tuning_suppressed);
    CHECK((app.can_tuning_suppression_reason_mask &
           AMS_TUNING_SUPPRESS_PROTECTED_DEADLINE) != 0u);
}
#endif

static void test_hil_parser_and_estimator_core(void){
    static CAN_HandleTypeDef hcan;
    init_fake_app(); app.board.canbus.hcan = &hcan;

    memset(&fake_rx_hdr, 0, sizeof(fake_rx_hdr));
    memset(fake_rx_data, 0, sizeof(fake_rx_data));
    fake_rx_hdr.IDE = CAN_ID_STD; fake_rx_hdr.StdId = AMS_HIL_CAN_ID_MEAS; fake_rx_hdr.DLC = 8;
    uint16_t v_10mV = 31500u; /* 315.00 V */
    int16_t i_10mA = -1234;   /* -12.34 A */
    int16_t t_cC = 2534;      /* 25.34 C */
    fake_rx_data[0]=(uint8_t)(v_10mV>>8); fake_rx_data[1]=(uint8_t)v_10mV;
    fake_rx_data[2]=(uint8_t)((uint16_t)i_10mA>>8); fake_rx_data[3]=(uint8_t)((uint16_t)i_10mA);
    fake_rx_data[4]=(uint8_t)((uint16_t)t_cC>>8); fake_rx_data[5]=(uint8_t)((uint16_t)t_cC);
    fake_rx_data[6]=77u; fake_tick=1234u;
    (void)host_receive_can_frame(&hcan);
    CHECK(app.hil.meas.fresh == 1u);
    CHECK(app.hil.meas.counter == 77u);
    CHECK(fabsf(app.hil.meas.v_pack_V - 315.0f) < 0.02f);
    CHECK(fabsf(app.hil.meas.i_pack_A + 12.34f) < 0.02f);
    CHECK(fabsf(app.hil.meas.t_surf_C - 25.34f) < 0.02f);

    fake_rx_hdr.StdId = AMS_HIL_CAN_ID_TRUTH; fake_rx_hdr.DLC = 8;
    uint16_t soc_d2 = 9876u; int16_t tc_cC = 2601; uint32_t step = 0x00012345u;
    fake_rx_data[0]=(uint8_t)(soc_d2>>8); fake_rx_data[1]=(uint8_t)soc_d2;
    fake_rx_data[2]=(uint8_t)((uint16_t)tc_cC>>8); fake_rx_data[3]=(uint8_t)((uint16_t)tc_cC);
    fake_rx_data[4]=78u; fake_rx_data[5]=(uint8_t)(step>>16); fake_rx_data[6]=(uint8_t)(step>>8); fake_rx_data[7]=(uint8_t)step;
    (void)host_receive_can_frame(&hcan);
    CHECK(app.hil.truth.fresh == 1u);
    CHECK(app.hil.truth.plant_step == step);
    CHECK(fabsf(app.hil.truth.soc_true - 0.9876f) < 0.0002f);
    CHECK(fabsf(app.hil.truth.t_core_C - 26.01f) < 0.02f);

    ams_estimator_init_default(&app.estimator);
    CHECK(app.estimator.instance_count == 1u);
    CHECK(ams_ekf_step(&app.estimator.inst[0], app.hil.meas.i_pack_A, app.hil.meas.v_pack_V, app.hil.meas.t_surf_C, 0.1f));
    ams_estimator_refresh_summary(&app.estimator, AMS_ESTIMATOR_INPUT_HIL_CAN, fake_tick);
    CHECK(app.estimator.inst[0].valid == 1u);
    CHECK(app.estimator.pack_soc >= 0.0f && app.estimator.pack_soc <= 1.0f);
    CHECK(app.estimator.pack_r0_ohm >= 0.005f && app.estimator.pack_r0_ohm <= 0.040f);

    tx_count = 0; tx_free_level = 3;
    CHECK(send_estimator_status(&app.board.canbus, &app) == HAL_OK);
    CHECK(tx_count == 1u);
    CHECK(tx_log[0].ide == CAN_ID_STD);
    CHECK(tx_log[0].stdid == AMS_ESTIMATOR_STATUS_CAN_ID);
    CHECK((tx_log[0].data[1] & AMS_EKF_FLAG_VALID) != 0u);
    CHECK((tx_log[0].data[1] & AMS_EKF_FLAG_HIL_SOURCE) != 0u);

    fake_rx_hdr.StdId = AMS_HIL_CAN_ID_MEAS; fake_rx_hdr.DLC = 8;
    v_10mV = 45000u; /* 450.00 V: proves 75s HIL uses 10 mV/count, not 1 mV/count. */
    i_10mA = 12345;  /* +123.45 A, positive discharge convention. */
    t_cC = -123;     /* -1.23 C signed temp handling. */
    fake_rx_data[0]=(uint8_t)(v_10mV>>8); fake_rx_data[1]=(uint8_t)v_10mV;
    fake_rx_data[2]=(uint8_t)((uint16_t)i_10mA>>8); fake_rx_data[3]=(uint8_t)((uint16_t)i_10mA);
    fake_rx_data[4]=(uint8_t)((uint16_t)t_cC>>8); fake_rx_data[5]=(uint8_t)((uint16_t)t_cC);
    fake_rx_data[6]=79u; fake_rx_data[7]=0u; fake_tick=1300u;
    (void)host_receive_can_frame(&hcan);
    CHECK(fabsf(app.hil.meas.v_pack_V - 450.0f) < 0.02f);
    CHECK(fabsf(app.hil.meas.i_pack_A - 123.45f) < 0.02f);
    CHECK(fabsf(app.hil.meas.t_surf_C + 1.23f) < 0.02f);
}

static void test_hil_adbms_image_replaces_raw_reads(void)
{
    init_fake_app();
    fake_tick = 1000u;

    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        for(uint8_t first = 0u; first < NCELLS; first = (uint8_t)(first + 3u))
        {
            uint16_t mv[3] = {3700u, 3701u, 3702u};
            for(uint8_t n = 0u; n < 3u; n++)
            {
                uint8_t cell = (uint8_t)(first + n);
                if(cell < NCELLS)
                {
                    mv[n] = (uint16_t)(3600u + ((uint16_t)seg * 15u) + cell);
                }
            }
            if((seg == 3u) && (first == 12u))
            {
                mv[2] = 4123u;
            }
            if((seg == 1u) && (first == 0u))
            {
                mv[0] = 3201u;
            }
            host_send_hil_cell_triplet(seg, first, mv[0], mv[1], mv[2]);
        }

        for(uint8_t first = 0u; first < NTEMPS; first = (uint8_t)(first + 3u))
        {
            int16_t t[3] = {250, 251, 252};
            for(uint8_t n = 0u; n < 3u; n++)
            {
                uint8_t sensor = (uint8_t)(first + n);
                if(sensor < NTEMPS)
                {
                    t[n] = (int16_t)(240 + (int16_t)seg + (int16_t)sensor);
                }
            }
            if((seg == 4u) && (first == 21u))
            {
                t[2] = 615;
            }
            if((seg == 0u) && (first == 0u))
            {
                t[0] = -55;
            }
            host_send_hil_temp_triplet(seg, first, t[0], t[1], t[2]);
        }
    }

    accumulator_hil_refresh_update_masks(&app.acc, fake_tick, AMS_HIL_ADBMS_IMAGE_TIMEOUT_MS);
    accumulator_update_voltage_stats_at(&app.acc, fake_tick);
    accumulator_update_temp_stats_at(&app.acc, fake_tick);

    CHECK(app.acc.voltage_full_updated);
    CHECK(app.acc.voltage_full_usable);
    CHECK(app.acc.valid_voltage_count == (uint16_t)(NSMBS * NCELLS));
    CHECK(app.acc.min_voltage_mv == 3201u);
    CHECK(app.acc.max_voltage_mv == 4123u);
    CHECK(accumulator_cell_voltage_mv(&app.acc, 3u, 14u) == 4123u);

    CHECK(app.acc.temp_full_updated);
    CHECK(app.acc.temp_full_usable);
    CHECK(app.acc.valid_temp_count == (uint16_t)(NSMBS * NTEMPS));
    CHECK(app.acc.min_temp_deci_c >= -56 && app.acc.min_temp_deci_c <= -54);
    CHECK(app.acc.max_temp_deci_c >= 614 && app.acc.max_temp_deci_c <= 616);

    fake_tick += (AMS_HIL_ADBMS_IMAGE_TIMEOUT_MS + 1u);
    accumulator_hil_refresh_update_masks(&app.acc, fake_tick, AMS_HIL_ADBMS_IMAGE_TIMEOUT_MS);
    accumulator_update_voltage_stats_at(&app.acc, fake_tick);
    accumulator_update_temp_stats_at(&app.acc, fake_tick);

    CHECK(app.acc.updated_voltage_count == 0u);
    CHECK(app.acc.updated_temp_count == 0u);
    CHECK(app.acc.voltage_full_updated == false);
    CHECK(app.acc.temp_full_updated == false);
    CHECK(app.acc.valid_voltage_count == (uint16_t)(NSMBS * NCELLS));
    CHECK(app.acc.valid_temp_count == (uint16_t)(NSMBS * NTEMPS));

    fake_tick += ACCUMULATOR_TEMP_STALE_TIMEOUT_MS;
    accumulator_hil_refresh_update_masks(&app.acc, fake_tick, AMS_HIL_ADBMS_IMAGE_TIMEOUT_MS);
    accumulator_update_voltage_stats_at(&app.acc, fake_tick);
    accumulator_update_temp_stats_at(&app.acc, fake_tick);

    CHECK(app.acc.valid_voltage_count == 0u);
    CHECK(app.acc.valid_temp_count == 0u);

#if AMS_HIL_REPLACE_ADBMS
    static CAN_HandleTypeDef hcan;

    /* When CAN is the measurement source, bus-off is an immediate hard
     * fail-low condition even in DISCHARGE; there is no 500 ms continuity
     * exception because measurement authority disappeared with the bus. */
    init_fake_app();
    fake_tick = 1900u;
    app.board.canbus.hcan = &hcan;
    app.board.canbus.started = true;
    app.board.canbus.notification_active = true;
    app.state = STATE_DISCARGE;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    fake_can_error = HAL_CAN_ERROR_BOF;
    canbus_poll_errors(&app.board.canbus, &app);
    CHECK(app.can_busoff_hard_fault_latched == true);
    CHECK(app.can_busoff_policy_latch_reason ==
          AMS_CAN_POLICY_LATCH_HIL_MEASUREMENT_LOSS);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);

    init_fake_app();
    fake_tick = 2000u;
    fake_adbms_lock_depth = 0u;
    fake_adbms_lock_max_depth = 0u;
    bms_pin_state = GPIO_PIN_RESET;
    app.state = STATE_DISCARGE;
    app.current_valid = true;
    app.current_fault = false;
    app.task_heartbeat_fault = false;

    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        for(uint8_t first = 0u; first < NCELLS; first = (uint8_t)(first + 3u))
        {
            host_send_hil_cell_triplet(seg, first, 3700u, 3700u, 3700u);
        }
        for(uint8_t first = 0u; first < NTEMPS; first = (uint8_t)(first + 3u))
        {
            host_send_hil_temp_triplet(seg, first, 250, 250, 250);
        }
    }

    CHECK(fake_adbms_lock_depth == 0u);
    CHECK(fake_adbms_lock_max_depth >= 1u);

    run_one_adbms_task_iteration(&app);

    CHECK(fake_adbms_lock_depth == 0u);

    CHECK(app.voltage_valid == true);
    CHECK(app.voltage_fault == false);
    CHECK(app.temp_valid == true);
    CHECK(app.temp_fault == false);
    CHECK(app.adbms_diag_fault == false);
    CHECK(app.acc.valid_voltage_count == (uint16_t)(NSMBS * NCELLS));
    CHECK(app.acc.valid_temp_count == (uint16_t)(NSMBS * NTEMPS));

    app.can_busoff_fault = true;
    app.can_recover_pending = true;
    app.adbms_balance_write_fault = true;
    CHECK(adbms_record_balance_write_result(&app, 0));
    CHECK(app.adbms_balance_write_fault == false);
    CHECK(app.adbms_diag_fault == true);
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    run_one_adbms_task_iteration(&app);
    CHECK(app.adbms_diag_fault == true);
    CHECK(app.adbms_last_diag_status == HAL_ERROR);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);
#endif
}
