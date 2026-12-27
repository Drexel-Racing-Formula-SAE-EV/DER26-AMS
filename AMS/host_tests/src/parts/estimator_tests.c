/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: measurement epochs, state of charge estimator, tuning messages and HIL input.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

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
