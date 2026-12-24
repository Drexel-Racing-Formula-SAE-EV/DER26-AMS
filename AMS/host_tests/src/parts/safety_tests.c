/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: fans, IMD, panic, fault log, watchdog and RTOS checks.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

static void test_fan_current_and_null_guards(void){
    fan_t fan={0}; uint32_t ccr=999; static TIM_HandleTypeDef htim; CHECK(fan_init(NULL,NULL,NULL,0,NULL,1) != 0); CHECK(fan_init(&fan,NULL,&htim,1000,&ccr,1)==0); CHECK(ccr==0u); CHECK(set_fan_percent(&fan,120.0f)==0 && ccr==1000u && fabsf(fan.duty_cycle-100.0f)<0.01f); CHECK(set_fan_percent(&fan,-10.0f)==0 && ccr==0u && fabsf(fan.duty_cycle)<0.01f);
    CHECK(current_sensor_convert(NULL) == 0.0f);
    CHECK(accumulator_set_balance(NULL) == -1); CHECK(accumulator_clear_balance(NULL) == -1); accumulator_update_voltage_stats(NULL); accumulator_update_temp_stats(NULL);
    CHECK(imd_read(NULL) == 1); imd_init(NULL, 0, NULL, NULL, 0, 0, NULL, 0);
}

static void test_imd_capture_validation(void)
{
    static TIM_HandleTypeDef htim;
    static GPIO_TypeDef status_port;
    imd_t imd;

    init_fake_app();
    fake_tick = 1000u;
    fake_tim_total_capture = 100u;
    fake_tim_high_capture = 50u;
    imd_init(&imd,
             1000u,
             &htim,
             NULL,
             TIM_CHANNEL_2,
             TIM_CHANNEL_1,
             &status_port,
             1u);
    CHECK(imd.capture_started == true);
    CHECK(imd.init_status == HAL_OK);
    CHECK(imd_read_at(&imd, fake_tick) != 0);
    imd_capture_event(&imd, fake_tick);
    CHECK(imd_read(&imd) == 0);
    CHECK(imd.status == IMD_NORMAL);
    CHECK(imd.OK_HS == true);
    CHECK(fabsf(imd.freq - 10.0f) < 0.01f);
    CHECK(fabsf(imd.duty - 50.0f) < 0.01f);

    /* Live CCR changes after the interrupt cannot tear the published tuple.
     * They take effect only when the next capture event snapshots both. */
    fake_tim_high_capture = 101u;
    CHECK(imd_read(&imd) == 0);
    CHECK(imd.high_count == 50u);
    imd_capture_event(&imd, fake_tick);
    CHECK(imd_read(&imd) != 0);
    CHECK(imd.status == IMD_UNKNOWN);

    /* An in-progress/torn ISR publication is never consumed as valid. */
    imd.capture_sequence = 1u;
    CHECK(imd_read_at(&imd, fake_tick) != 0);
    CHECK(imd.status == IMD_UNKNOWN);
    imd.capture_sequence = 2u;
    CHECK(imd.OK_HS == false);
    CHECK(imd.duty == 0.0f);
    CHECK(imd.freq == 0.0f);

    /* Full-width captures must not overflow high_count * 100 before the
     * floating-point duty conversion. */
    fake_tim_total_capture = UINT32_MAX;
    fake_tim_high_capture = UINT32_MAX;
    imd_init(&imd,
             UINT32_MAX,
             &htim,
             NULL,
             TIM_CHANNEL_2,
             TIM_CHANNEL_1,
             &status_port,
             1u);
    imd_capture_event(&imd, fake_tick);
    CHECK(imd_read(&imd) == 0);
    CHECK(isfinite(imd.duty));
    CHECK(fabsf(imd.duty - 100.0f) < 0.01f);

    /* Corrupt clock/capture values can produce a frequency above INT_MAX.
     * Reject it before the status-code float-to-int conversion. */
    fake_tim_total_capture = 1u;
    fake_tim_high_capture = 0u;
    imd_init(&imd,
             UINT32_MAX,
             &htim,
             NULL,
             TIM_CHANNEL_2,
             TIM_CHANNEL_1,
             &status_port,
             1u);
    imd_capture_event(&imd, fake_tick);
    CHECK(imd_read(&imd) != 0);
    CHECK(imd.status == IMD_UNKNOWN);

    fake_tim_base_start_status = HAL_ERROR;
    imd_init(&imd,
             1000u,
             &htim,
             NULL,
             TIM_CHANNEL_2,
             TIM_CHANNEL_1,
             &status_port,
             1u);
    CHECK(imd.capture_started == false);
    CHECK(imd.init_status == HAL_ERROR);
    CHECK(imd_read(&imd) != 0);

    fake_tim_base_start_status = HAL_OK;
    imd_init(&imd,
             0u,
             &htim,
             NULL,
             TIM_CHANNEL_2,
             TIM_CHANNEL_1,
             &status_port,
             1u);
    CHECK(imd.capture_started == true);
    CHECK(imd_read(&imd) != 0);

    /* A plausible capture register value must not stay healthy after the PWM
     * edges stop, including when the RTOS tick wraps. */
    fake_tim_total_capture = 100u;
    fake_tim_high_capture = 50u;
    imd_init(&imd,
             1000u,
             &htim,
             NULL,
             TIM_CHANNEL_2,
             TIM_CHANNEL_1,
             &status_port,
             1u);
    fake_tick = UINT32_MAX - 20u;
    imd_capture_event(&imd, fake_tick);
    CHECK(imd_read_at(&imd, 30u) == 0);
    CHECK(imd_read_at(&imd,
                      (uint32_t)(fake_tick + AMS_IMD_CAPTURE_TIMEOUT_MS + 1u)) != 0);
    CHECK(imd.status == IMD_UNKNOWN);
    CHECK(imd.OK_HS == false);

    /* The task publishes a coherent fail-closed snapshot and immediately
     * drops BMS_OK when capture freshness is lost. */
    init_fake_app();
    fake_tick = 2000u;
    fake_tim_total_capture = 100u;
    fake_tim_high_capture = 50u;
    imd_init(&app.board.imd,
             1000u,
             &htim,
             NULL,
             TIM_CHANNEL_2,
             TIM_CHANNEL_1,
             &status_port,
             1u);
    imd_capture_event(&app.board.imd, fake_tick);
    CHECK(imd_task_update(&app, fake_tick));
    CHECK(app.imd_valid == true);
    CHECK(app.imd_ok == true);
    CHECK(app.imd_fault == false);
    CHECK(app.imd_last_valid_tick == fake_tick);
    CHECK((app.heartbeat.seen_mask & AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_IMD)) != 0u);

    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    fake_tick += AMS_IMD_CAPTURE_TIMEOUT_MS + 1u;
    CHECK(!imd_task_update(&app, fake_tick));
    CHECK(app.imd_valid == false);
    CHECK(app.imd_ok == false);
    CHECK(app.imd_fault == true);
    CHECK(app.imd_status == IMD_UNKNOWN);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);
}



static void test_safety_panic_reset_watchdog_and_log(void)
{
    init_fake_app();
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    ams_safety_host_set_fault_regs(0x00000011u, 0x00000022u, 0x00000033u, 0x00000044u);
    ams_safety_panic(AMS_PANIC_HARDFAULT);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);
    CHECK(ams_safety_host_bms_forced_low() == true);
    set_bms(true);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);

    const ams_panic_record_t *panic = ams_safety_panic_record();
    CHECK(panic->panic_reason == AMS_PANIC_HARDFAULT);
    CHECK(panic->cfsr == 0x00000011u);
    CHECK(panic->hfsr == 0x00000022u);
    CHECK(panic->mmfar == 0x00000033u);
    CHECK(panic->bfar == 0x00000044u);
    CHECK(panic->reset_count == 1u);

    ams_safety_host_set_reset_csr(RCC_CSR_IWDGRSTF | RCC_CSR_PORRSTF);
    ams_safety_record_reset_cause();
    ams_safety_sync_app(&app);
    CHECK((app.reset_flags & RCC_CSR_IWDGRSTF) != 0u);
    CHECK((app.reset_flags & RCC_CSR_PORRSTF) != 0u);
    CHECK(app.last_panic_reason == AMS_PANIC_HARDFAULT);
    CHECK(app.safety_panic_count == 1u);

    char reset_buf[128];
    ams_safety_format_reset_flags(app.reset_flags, reset_buf, sizeof(reset_buf));
    CHECK(strstr(reset_buf, "IWDG=1") != NULL);
    CHECK(strstr(reset_buf, "POR=1") != NULL);

    const ams_fault_log_t *log = ams_fault_log_get();
    CHECK(log->count >= 2u);
    ams_fault_log_clear();
    CHECK(ams_fault_log_get()->count == 0u);

    ams_fault_log_event(AMS_FAULT_LOG_BOOT, 1u, 2u, 3u);
    ams_fault_log_t snapshot;
    CHECK(ams_fault_log_snapshot(&snapshot));
    CHECK(snapshot.count == 1u);
    CHECK(snapshot.entry[0].event == AMS_FAULT_LOG_BOOT);
    ams_fault_log_event(AMS_FAULT_LOG_CAN_RECOVERED, 4u, 5u, 6u);
    CHECK(snapshot.count == 1u);
    CHECK(ams_fault_log_get()->count == 2u);
    CHECK(strcmp(ams_fault_log_event_str(AMS_FAULT_LOG_AIR_FAULT_LATCH),
                 "AIR_FAULT_LATCH") == 0);
    CHECK(strcmp(ams_fault_log_event_str(AMS_FAULT_LOG_STATE_TRANSITION),
                 "STATE_TRANSITION") == 0);
    CHECK(!ams_fault_log_snapshot(NULL));
}

static void test_retained_fault_log_integrity_recovery(void)
{
    ams_fault_log_t snapshot;

    ams_safety_host_reset_state();
    ams_safety_host_set_reset_csr(RCC_CSR_PORRSTF);
    ams_safety_record_reset_cause();
    CHECK(ams_fault_log_snapshot(&snapshot));
    CHECK(snapshot.boot_sequence == 1u);
    CHECK(snapshot.count == 1u);
    CHECK(snapshot.entry[0].boot_sequence == 1u);
    CHECK(snapshot.entry[0].event == AMS_FAULT_LOG_RESET_CAUSE);

    /* Model the next boot while retaining .noinit state. */
    ams_safety_host_set_reset_csr(RCC_CSR_IWDGRSTF);
    ams_safety_record_reset_cause();
    CHECK(ams_fault_log_snapshot(&snapshot));
    CHECK(snapshot.boot_sequence == 2u);
    CHECK(snapshot.count == 2u);
    CHECK(snapshot.entry[1].boot_sequence == 2u);

    ams_safety_host_reset_state();
    ams_fault_log_clear();
    ams_fault_log_event(AMS_FAULT_LOG_BOOT, 10u, 11u, 12u);
    ams_fault_log_event(AMS_FAULT_LOG_CAN_RECOVERED, 20u, 21u, 22u);
    ams_fault_log_event(AMS_FAULT_LOG_CURRENT_LATCH, 30u, 31u, 32u);

    CHECK(ams_fault_log_snapshot(&snapshot));
    CHECK(snapshot.magic == AMS_FAULT_LOG_MAGIC);
    CHECK(snapshot.version == AMS_FAULT_LOG_VERSION);
    CHECK(snapshot.entry_size == sizeof(ams_fault_log_entry_t));
    CHECK(snapshot.count == 3u);
    CHECK(snapshot.next_sequence == 4u);
    CHECK(snapshot.entry[0].sequence == 1u);
    CHECK(snapshot.entry[1].sequence == 2u);
    CHECK(snapshot.entry[2].sequence == 3u);
    CHECK(snapshot.entry[2].commit == AMS_FAULT_LOG_ENTRY_COMMIT);
    CHECK(snapshot.entry[2].crc32 != 0u);

    /* Model reset after a destination was invalidated but before its final
     * commit word was published. The partial record must disappear while the
     * older and newer committed records remain ordered. */
    ams_safety_host_fault_log_invalidate_entry(1u);
    CHECK(ams_fault_log_snapshot(&snapshot));
    CHECK(snapshot.count == 2u);
    CHECK(snapshot.write_index == 2u);
    CHECK(snapshot.next_sequence == 4u);
    CHECK(snapshot.entry[0].event == AMS_FAULT_LOG_BOOT);
    CHECK(snapshot.entry[0].sequence == 1u);
    CHECK(snapshot.entry[1].event == AMS_FAULT_LOG_CURRENT_LATCH);
    CHECK(snapshot.entry[1].sequence == 3u);

    ams_fault_log_event(AMS_FAULT_LOG_TEMP_LATCH, 40u, 41u, 42u);
    CHECK(ams_fault_log_snapshot(&snapshot));
    CHECK(snapshot.count == 3u);
    CHECK(snapshot.entry[2].sequence == 4u);

    /* A committed marker with a damaged payload/CRC is not trusted. */
    ams_safety_host_fault_log_corrupt_entry_crc(0u);
    CHECK(ams_fault_log_snapshot(&snapshot));
    CHECK(snapshot.count == 2u);
    CHECK(snapshot.entry[0].sequence == 3u);
    CHECK(snapshot.entry[1].sequence == 4u);
    CHECK(snapshot.next_sequence == 5u);

    /* Header progress may lag or tear independently of an entry commit. The
     * sequence scan must restore it without discarding valid records. */
    ams_safety_host_fault_log_corrupt_metadata(UINT32_MAX,
                                               UINT32_MAX,
                                               0u);
    CHECK(ams_fault_log_snapshot(&snapshot));
    CHECK(snapshot.count == 2u);
    CHECK(snapshot.write_index == 2u);
    CHECK(snapshot.next_sequence == 5u);

    ams_fault_log_clear();
    for(uint32_t index = 0u; index < (AMS_FAULT_LOG_DEPTH + 8u); index++)
    {
        ams_fault_log_event(AMS_FAULT_LOG_BOOT,
                            (uint16_t)index,
                            index,
                            ~index);
    }
    CHECK(ams_fault_log_snapshot(&snapshot));
    CHECK(snapshot.count == AMS_FAULT_LOG_DEPTH);
    CHECK(snapshot.next_sequence == (AMS_FAULT_LOG_DEPTH + 9u));
    for(uint32_t offset = 0u; offset < snapshot.count; offset++)
    {
        uint32_t ring_index =
            (snapshot.write_index + AMS_FAULT_LOG_DEPTH - snapshot.count +
             offset) % AMS_FAULT_LOG_DEPTH;
        CHECK(snapshot.entry[ring_index].reason == (uint16_t)(offset + 8u));
        CHECK(snapshot.entry[ring_index].sequence == (offset + 9u));
        CHECK(snapshot.entry[ring_index].commit ==
              AMS_FAULT_LOG_ENTRY_COMMIT);
    }
}

static void sil_make_measurement_gates_ready(app_data_t *d)
{
    d->voltage_valid = true;
    d->voltage_read_fault = false;
    d->voltage_fault = false;
    d->current_valid = true;
    d->current_fault = false;
    d->current_sensor_fault = false;
    d->temp_valid = true;
    d->temp_authority_valid = true;
    d->temp_authority_oldest_tick = fake_tick;
    d->temp_read_fault = false;
    d->temp_fault = false;
    d->adbms_diag_fault = false;
    d->charger_fault = false;
    d->fuse_fault = false;
    d->imd_valid = true;
    d->imd_ok = true;
    d->imd_fault = false;
    d->imd_status = IMD_NORMAL;
}

static void sil_make_watchdog_ready(app_data_t *d)
{
    sil_make_measurement_gates_ready(d);
    d->state = STATE_DISCARGE;
    d->current_fault_mode = CURRENT_FAULT_MODE_DRIVE;
    d->heartbeat.boot_tick = 0u;
    sil_mark_all_heartbeats_alive(d);
    (void)ams_heartbeat_update(d, fake_tick);
}

static void test_watchdog_feed_gate(void)
{
    init_fake_app();
    fake_tick = AMS_HEARTBEAT_STARTUP_GRACE_MS + 100u;
    app.heartbeat.boot_tick = 0u;
    ams_safety_watchdog_enable_runtime(&app, true);
    (void)ams_heartbeat_update(&app, fake_tick);
    ams_safety_watchdog_task_update(&app);

#if AMS_ENABLE_IWDG
    CHECK(app.watchdog_runtime_enabled == true);
    CHECK(app.watchdog_hw_started == true);
    CHECK(app.watchdog_feed_count == 0u);
    CHECK(app.watchdog_last_block_reason != AMS_WATCHDOG_BLOCK_NONE);

    sil_make_watchdog_ready(&app);
    ams_safety_watchdog_task_update(&app);
    CHECK(app.watchdog_hw_started == true);
    CHECK(app.watchdog_feed_count == 1u);
    CHECK(app.watchdog_last_block_reason == AMS_WATCHDOG_BLOCK_NONE);

    /* External/process faults fail BMS_OK through their own safety paths but
     * must not turn the software-liveness watchdog into a reset loop. */
    app.fuse_fault = true;
    app.voltage_fault = true;
    app.temp_fault = true;
    app.current_fault = true;
    app.charger_fault = true;
    app.adbms_diag_fault = true;
    app.can_busoff_hard_fault_latched = true;
    ams_safety_watchdog_task_update(&app);
    CHECK(app.watchdog_feed_count == 2u);
    CHECK(app.watchdog_last_block_reason == AMS_WATCHDOG_BLOCK_NONE);
    CHECK(ams_safety_watchdog_ok(&app) == true);
    app.fuse_fault = false;
    app.voltage_fault = false;
    app.temp_fault = false;
    app.current_fault = false;
    app.charger_fault = false;
    app.adbms_diag_fault = false;
    app.can_busoff_hard_fault_latched = false;

    /* Internal RTOS integrity/resource failures remain reset-worthy. */
    app.rtos_fault = true;
    ams_safety_watchdog_task_update(&app);
    CHECK(app.watchdog_feed_count == 2u);
    CHECK(app.watchdog_last_block_reason == AMS_WATCHDOG_BLOCK_RTOS_INTEGRITY);
    CHECK(ams_safety_watchdog_ok(&app) == false);
    app.rtos_fault = false;

    app.task_heartbeat_fault = true;
    app.heartbeat.safety_stale_mask = AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_ADBMS);
    ams_safety_watchdog_task_update(&app);
    CHECK(app.watchdog_feed_count == 2u);
    CHECK(app.watchdog_block_count >= 1u);
    CHECK(app.watchdog_last_block_reason == AMS_WATCHDOG_BLOCK_HEARTBEAT);
#else
    CHECK(app.watchdog_runtime_enabled == false);
    CHECK(app.watchdog_feed_count == 0u);
    CHECK(app.watchdog_last_block_reason == AMS_WATCHDOG_BLOCK_NOT_ENABLED);
#endif
}

static void test_watchdog_boot_arm_and_startup_grace(void)
{
    init_fake_app();
    fake_tick = 100u;
    ams_heartbeat_init(&app, fake_tick);
    ams_safety_watchdog_boot_arm(&app);
    ams_safety_watchdog_task_update(&app);

#if AMS_ENABLE_IWDG
    CHECK(app.watchdog_runtime_enabled == true);
    CHECK(app.watchdog_hw_started == true);
    CHECK(app.watchdog_feed_count == 1u);
    CHECK(app.watchdog_last_feed_tick == fake_tick);
    CHECK(app.watchdog_last_block_reason == AMS_WATCHDOG_BLOCK_STARTUP_GRACE);

    fake_tick += AMS_HEARTBEAT_STARTUP_GRACE_MS + 1u;
    sil_mark_all_heartbeats_alive(&app);
    (void)ams_heartbeat_update(&app, fake_tick);
    app.hard_fault = true;
    ams_safety_watchdog_task_update(&app);
    CHECK(app.watchdog_feed_count == 2u);
    CHECK(app.watchdog_last_block_reason == AMS_WATCHDOG_BLOCK_NONE);
#else
    CHECK(app.watchdog_runtime_enabled == false);
    CHECK(app.watchdog_hw_started == false);
    CHECK(app.watchdog_feed_count == 0u);
    CHECK(app.watchdog_last_block_reason == AMS_WATCHDOG_BLOCK_NOT_ENABLED);
#endif
}

static void test_watchdog_start_failure_is_fail_closed(void)
{
#if AMS_ENABLE_IWDG
    init_fake_app();

    /* Recreate a boot where the target's IWDG status bits never complete the
     * start handshake.  This host-only flag models that register-level fault. */
    ams_safety_host_reset_state();
    app.watchdog_runtime_enabled = false;
    app.watchdog_hw_started = false;
    app.watchdog_feed_count = 0u;
    app.watchdog_block_count = 0u;
    app.watchdog_last_logged_block_reason = AMS_WATCHDOG_BLOCK_NONE;
    g_host_watchdog_start_fail = true;

    fake_tick = AMS_HEARTBEAT_STARTUP_GRACE_MS + 100u;
    sil_make_watchdog_ready(&app);
    ams_safety_watchdog_boot_arm(&app);

    CHECK(app.watchdog_runtime_enabled == true);
    CHECK(app.watchdog_hw_started == false);
    CHECK(ams_safety_watchdog_ok(&app) == false);

    set_bms(true);
    error_task_update(&app, fake_tick);
    CHECK(app.bms_state == false);
    CHECK(app.watchdog_feed_count == 0u);
    CHECK(app.watchdog_block_count == 1u);
    CHECK(app.watchdog_last_block_reason == AMS_WATCHDOG_BLOCK_START_FAILED);

    /* Once the modeled hardware fault clears, the next healthy supervisor
     * update starts and feeds the watchdog normally. */
    g_host_watchdog_start_fail = false;
    ams_safety_watchdog_task_update(&app);
    CHECK(app.watchdog_hw_started == true);
    CHECK(app.watchdog_feed_count == 1u);
    CHECK(app.watchdog_last_block_reason == AMS_WATCHDOG_BLOCK_NONE);
#endif
}

static void test_rtos_stack_heap_diag_and_faults(void)
{
    init_fake_app();
    app.error_task = (TaskHandle_t)0x1000u;
    app.current_task = (TaskHandle_t)0x1001u;
    app.adbms_task = (TaskHandle_t)0x1002u;
    app.canbus_task = (TaskHandle_t)0x1003u;
    app.estimator_task = (TaskHandle_t)0x1004u;
    app.fan_task = (TaskHandle_t)0x1005u;
    app.cli_task = (TaskHandle_t)0x1006u;

    ams_rtos_host_set_heap(1024u, 1024u);
    ams_rtos_host_set_stack_high_water(AMS_RTOS_TASK_ERROR, 160u);
    ams_rtos_host_set_stack_high_water(AMS_RTOS_TASK_CURRENT, 140u);
    ams_rtos_host_set_stack_high_water(AMS_RTOS_TASK_ADBMS, 300u);
    ams_rtos_host_set_stack_high_water(AMS_RTOS_TASK_CAN, 300u);
    ams_rtos_host_set_stack_high_water(AMS_RTOS_TASK_ESTIMATOR, 300u);
    ams_rtos_host_set_stack_high_water(AMS_RTOS_TASK_FAN, 120u);
    ams_rtos_host_set_stack_high_water(AMS_RTOS_TASK_CLI, 200u);

    ams_rtos_diag_update(&app);
    CHECK(app.rtos_heap_warning == true);
    CHECK(app.rtos_stack_warning == true);
    CHECK(app.rtos_fault == false);
    CHECK(app.rtos_min_stack_high_water_words == 120u);
    CHECK((app.rtos_stack_warn_mask & AMS_RTOS_TASK_BIT(AMS_RTOS_TASK_ADBMS)) != 0u);
    CHECK((app.rtos_fault_flags & AMS_RTOS_FAULT_FLAG_LOW_HEAP_WARN) != 0u);
    CHECK((app.rtos_fault_flags & AMS_RTOS_FAULT_FLAG_LOW_STACK_WARN) != 0u);

    sil_make_watchdog_ready(&app);
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    run_one_error_task_iteration(&app);
    CHECK(app.soft_fault == true);
    CHECK(app.hard_fault == false);
    CHECK(app.rtos_stack_critical == false);
    CHECK(app.bms_state == true);

    /* A critical stack margin must be fail-low before an actual overflow. */
    ams_rtos_host_set_stack_high_water(AMS_RTOS_TASK_CAN, 100u);
    ams_rtos_diag_update(&app);
    CHECK(app.rtos_stack_critical == true);
    CHECK((app.rtos_stack_critical_mask & AMS_RTOS_TASK_BIT(AMS_RTOS_TASK_CAN)) != 0u);
    CHECK((app.rtos_fault_flags & AMS_RTOS_FAULT_FLAG_LOW_STACK_CRITICAL) != 0u);
    run_one_error_task_iteration(&app);
    CHECK(app.hard_fault == true);
    CHECK(app.bms_state == false);

    init_fake_app();
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    fake_tick = 77u;
    ams_rtos_set_fault(&app, AMS_RTOS_FAULT_STACK_OVERFLOW, AMS_RTOS_TASK_CLI, 0u);
    CHECK(app.rtos_fault == true);
    CHECK(app.rtos_stack_overflow_count == 1u);
    CHECK(app.rtos_last_fault_reason == AMS_RTOS_FAULT_STACK_OVERFLOW);
    CHECK(app.rtos_last_fault_task == AMS_RTOS_TASK_CLI);
    run_one_error_task_iteration(&app);
    CHECK(app.hard_fault == true);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);

    init_fake_app();
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    ams_rtos_assert_failed("host", 1234);
    CHECK(app.rtos_fault == true);
    CHECK(app.rtos_assert_fail_count == 1u);
    CHECK(app.rtos_last_assert_line == 1234u);
    CHECK(app.rtos_last_fault_reason == AMS_RTOS_FAULT_ASSERT_FAILED);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);
    CHECK(ams_safety_panic_active() == true);
}
