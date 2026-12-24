/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: CAN bus-off recovery and safety policy by state.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

static void test_can_busoff_sets_fault_and_recovers(void)
{
    static CAN_HandleTypeDef hcan;

    /* ABOM recovery model: error ISR/task records bus-off, bxCAN may return
     * to LISTENING on its own, and the CAN task clears the historical HAL BOF
     * code before resuming application TX. No ISR performs re-init. */
    init_fake_app();
    app.board.canbus.hcan = &hcan;
    app.board.canbus.started = true;
    app.board.canbus.notification_active = true;
    charger_init(&app.board.charger, &app.board.canbus);
    app.state = STATE_CHARGE;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    fake_tick = 100u;
    fake_can_error = HAL_CAN_ERROR_BOF;

    uint32_t epoch_before = app.board.canbus.tx_scheduler.controller_epoch;
    HAL_CAN_ErrorCallback(&hcan);
    CHECK(app.can_authority_ready == false);
    CHECK(app.can_busoff_recovery_active == true);
    CHECK(app.can_busoff_recovery_start_tick == 100u);
    CHECK(app.can_busoff_recovery_state == (uint8_t)STATE_CHARGE);
    CHECK(app.can_busoff_hard_fault_latched == true);
    CHECK(app.can_busoff_policy_latch_reason ==
          AMS_CAN_POLICY_LATCH_CHARGE_BUSOFF);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);

    /* Task observation may be nearly one CAN period later, but the safety
     * epoch and state classification remain those of the physical BOFF ISR. */
    fake_tick = 190u;
    app.state = STATE_DISCARGE;
    canbus_poll_errors(&app.board.canbus, &app);
    CHECK(app.can_busoff_recovery_start_tick == 100u);
    CHECK(app.can_busoff_recovery_state == (uint8_t)STATE_CHARGE);
    CHECK(app.canbus_fault == true);
    CHECK(app.can_busoff_fault == true);
    CHECK(app.can_recover_pending == true);
    CHECK(app.can_busoff_count == 1u);
    CHECK(app.board.canbus.tx_phase != CANBUS_TX_RUNNING);
    /* Bus-off first suspends/aborts owned mailboxes. The scheduler epoch is
     * reset only after ABOM recovery and mailbox settlement completes. */
    CHECK(app.board.canbus.tx_scheduler.controller_epoch == epoch_before);
    CHECK(app.charger_fault == true);
    CHECK(app.board.charger.communication_fail == true);
    CHECK(app.can_busoff_recovery_active == true);
    CHECK(app.can_authority_ready == false);
    CHECK(app.can_busoff_hard_fault_latched == true);
    CHECK(app.can_busoff_policy_latch_reason ==
          AMS_CAN_POLICY_LATCH_CHARGE_BUSOFF);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);

    /* Host controller reports LISTENING, modeling ABOM having electrically
     * rejoined. Firmware then owns the supervised resume decision. */
    fake_tick += 5u;
    canbus_poll_errors(&app.board.canbus, &app);
    CHECK(app.can_busoff_fault == false);
    CHECK(app.can_recover_pending == false);
    CHECK(app.can_recover_count == 1u);
    CHECK(app.board.canbus.tx_scheduler.controller_epoch != epoch_before);
    CHECK(app.can_error_code == HAL_CAN_ERROR_NONE);
    CHECK(app.canbus_fault == false);
    CHECK(fake_can_error == HAL_CAN_ERROR_NONE);
    CHECK(app.board.canbus.tx_phase != CANBUS_TX_RUNNING);
    CHECK(app.board.canbus.tx_phase == CANBUS_TX_REFRESH);
    CHECK(app.can_busoff_recovery_active == true);
    CHECK(app.can_authority_ready == false);
    CHECK(app.can_busoff_hard_fault_latched == true);

    /* If clearing the historical HAL error fails, transport stays faulted but
     * the driver does not stop/restart the controller from ISR context. */
    init_fake_app();
    app.board.canbus.hcan = &hcan;
    app.board.canbus.started = true;
    app.board.canbus.notification_active = true;
    app.state = STATE_CHARGE;
    fake_tick = 1000u;
    fake_can_error = HAL_CAN_ERROR_BOF;
    canbus_poll_errors(&app.board.canbus, &app);
    uint32_t first_recovery_tick = app.can_last_error_tick;
    fake_can_recover_status = HAL_ERROR;
    fake_tick += 5u;
    canbus_poll_errors(&app.board.canbus, &app);
    CHECK(app.can_busoff_fault == true);
    CHECK(app.can_recover_pending == true);
    CHECK(app.can_recover_count == 0u);
    CHECK(app.canbus_fault == true);
    CHECK(app.board.canbus.started == true);
    CHECK(app.board.canbus.notification_active == true);
    CHECK(app.can_last_error_tick > first_recovery_tick);

    fake_can_recover_status = HAL_OK;
    fake_tick += 5u;
    canbus_poll_errors(&app.board.canbus, &app);
    CHECK(app.can_busoff_fault == false);
    CHECK(app.can_recover_pending == false);
    CHECK(app.can_recover_count == 1u);
    CHECK(app.canbus_fault == false);

    /* Three distinct bus-off events inside 10 s intentionally latch
     * APPLICATION TX off. ABOM may still recover electrically after event 3;
     * firmware keeps the transport fault latched until explicit service. */
    init_fake_app();
    app.board.canbus.hcan = &hcan;
    app.board.canbus.started = true;
    app.board.canbus.notification_active = true;
    fake_can_recover_status = HAL_OK;
    fake_tick = 2000u;
    for(uint8_t event = 0u; event < 3u; event++)
    {
        fake_can_error = HAL_CAN_ERROR_BOF;
        canbus_poll_errors(&app.board.canbus, &app);
        CHECK(app.can_busoff_count == (uint32_t)event + 1u);
        fake_tick += 10u;
        canbus_poll_errors(&app.board.canbus, &app);
        if(event < 2u)
        {
            CHECK(app.can_busoff_fault == false);
            CHECK(app.board.canbus.tx_latched_inhibit == false);
        }
    }
    CHECK(app.board.canbus.tx_latched_inhibit == true);
    CHECK(app.can_busoff_fault == true);
    CHECK(app.can_recover_pending == false);
    CHECK(app.canbus_fault == true);
    CHECK(app.can_busoff_hard_fault_latched == true);
    CHECK(app.can_busoff_policy_latch_reason ==
          AMS_CAN_POLICY_LATCH_REPEATED_BUSOFF);

    init_fake_app();
    app.board.canbus.hcan = &hcan;
    fake_tick = 5000u;
    fake_can_error = HAL_CAN_ERROR_ACK;
    canbus_poll_errors(&app.board.canbus, &app);
    CHECK(app.canbus_fault == true);
    CHECK(app.can_error_code == HAL_CAN_ERROR_ACK);
    CHECK(app.can_error_count == 1u);
    CHECK(app.can_last_error_tick == 5000u);
    CHECK(fake_can_error == HAL_CAN_ERROR_NONE);

    /* A second, identical controller error is still a new occurrence. Its
     * event must refresh the soft-fault age even though the error bits did not
     * change from ACK to a different code. */
    fake_tick = 5000u + (AMS_CAN_ERROR_SOFT_HOLD_MS / 2u);
    fake_can_error = HAL_CAN_ERROR_ACK;
    HAL_CAN_ErrorCallback(&hcan);
    canbus_poll_errors(&app.board.canbus, &app);
    CHECK(app.can_error_code == HAL_CAN_ERROR_ACK);
    CHECK(app.can_error_count == 2u);
    CHECK(app.can_last_error_tick == fake_tick);
    CHECK(fake_can_error == HAL_CAN_ERROR_NONE);

    /* The first event's original hold deadline is no longer sufficient. */
    fake_tick = 5000u + AMS_CAN_ERROR_SOFT_HOLD_MS + 1u;
    canbus_poll_errors(&app.board.canbus, &app);
    CHECK(app.canbus_fault == true);

    fake_tick = 5000u + (AMS_CAN_ERROR_SOFT_HOLD_MS / 2u) +
                AMS_CAN_ERROR_SOFT_HOLD_MS + 1u;
    canbus_poll_errors(&app.board.canbus, &app);
    CHECK(app.canbus_fault == false);
}

static void sil_prepare_can_policy_ready(app_data_t *d)
{
    sil_make_measurement_gates_ready(d);
    d->adbms_balance_active = false;
    d->adbms_balance_durable_zero_verified = true;
    d->current_fault_mode = CURRENT_FAULT_MODE_DRIVE;
    d->board.canbus.started = true;
    d->board.canbus.notification_active = true;
    d->can_authority_ready = true;
    sil_mark_all_heartbeats_alive(d);
    (void)ams_heartbeat_update(d, fake_tick);
}

static void sil_inject_busoff_after_authority_decision(void)
{
    canbus_record_busoff_event(&app.board.canbus, &app, fake_tick,
                               (uint8_t)app.state);
}

static void sil_mark_can_transport_settled_after_busoff(app_data_t *d)
{
    d->board.canbus.started = true;
    d->board.canbus.notification_active = true;
    d->canbus_fault = false;
    d->can_busoff_fault = false;
    d->can_recover_pending = false;
    d->board.canbus.busoff_event_pending = false;
    d->board.canbus.tx_phase = CANBUS_TX_RUNNING;
    d->board.canbus.tx_latched_inhibit = false;
}

static void test_can_state_dependent_safety_policy(void)
{
    static CAN_HandleTypeDef hcan;

    /* Software acceptance of a protected generation is not proof of bus
     * delivery. Authority remains false until the scheduler's required-set
     * completion generation advances after real mailbox completion. */
    init_fake_app();
    app.board.canbus.hcan = &hcan;
    app.board.canbus.started = true;
    app.board.canbus.notification_active = true;
    app.can_authority_ready = false;
    app.can_busoff_recovery_active = true;
    app.can_authority_complete_generation_baseline = 7u;
    app.board.canbus.tx_scheduler.
        protected_required_last_complete_generation = 7u;
    canbus_update_authority_from_wire_completion(&app, &app.board.canbus);
    CHECK(app.can_authority_ready == false);
    CHECK(app.can_busoff_recovery_active == true);
    app.board.canbus.tx_scheduler.
        protected_required_last_complete_generation = 8u;
    canbus_update_authority_from_wire_completion(&app, &app.board.canbus);
    CHECK(app.can_authority_ready == true);
    CHECK(app.can_busoff_recovery_active == false);
    CHECK(app.can_authority_complete_generation_baseline == 8u);

    /* A BOFF ISR arriving at the authority decision boundary must win over
     * the task's on-wire completion observation. The task may establish
     * authority while interrupts are masked, but the pending event must revoke
     * it before the critical section returns to normal execution. */
    init_fake_app();
    app.board.canbus.hcan = &hcan;
    app.board.canbus.started = true;
    app.board.canbus.notification_active = true;
    app.state = STATE_DISCARGE;
    app.can_authority_ready = false;
    app.can_authority_complete_generation_baseline = 10u;
    app.board.canbus.tx_scheduler.
        protected_required_last_complete_generation = 11u;
    app.board.canbus.tx_scheduler.protected_required_last_complete_tick = 100u;
    fake_tick = 101u;
    critical_exit_hook = sil_inject_busoff_after_authority_decision;
    canbus_update_authority_from_wire_completion(&app, &app.board.canbus);
    CHECK(app.board.canbus.busoff_event_sequence == 1u);
    CHECK(app.can_authority_ready == false);
    CHECK(app.can_busoff_fault == true);
    CHECK(app.canbus_fault == true);

    /* START cannot transition into an authority-capable state until one fresh
     * required protected generation has completed on the wire. */
    init_fake_app();
    fake_tick = AMS_HEARTBEAT_STARTUP_GRACE_MS + 100u;
    sil_prepare_can_policy_ready(&app);
    app.state = STATE_START;
    app.can_authority_ready = false;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    error_task_update(&app, fake_tick);
    CHECK(app.state == STATE_START);
    CHECK(app.bms_state == false);

    app.board.canbus.hcan = &hcan;
    tx_count = 0u;
    tx_free_level = 3u;
    run_one_canbus_task_iteration(&app);
    CHECK(app.can_authority_ready == true);
    sil_mark_all_heartbeats_alive(&app);
    (void)ams_heartbeat_update(&app, fake_tick);
    error_task_update(&app, fake_tick);
    CHECK(app.state == STATE_DISCARGE);
    CHECK(app.bms_state == false); /* transition cycle is deliberately fail-low */

    /* A transient drive-state bus-off gets a bounded grace interval. The CAN
     * task is still alive, so software heartbeats remain fresh and BMS_OK may
     * stay asserted until the 500 ms communication deadline. */
    init_fake_app();
    app.board.canbus.hcan = &hcan;
    app.board.canbus.started = true;
    app.board.canbus.notification_active = true;
    fake_tick = AMS_HEARTBEAT_STARTUP_GRACE_MS + 1000u;
    sil_prepare_can_policy_ready(&app);
    app.state = STATE_DISCARGE;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    fake_can_error = HAL_CAN_ERROR_BOF;
    const uint32_t drive_busoff_tick = fake_tick;
    HAL_CAN_ErrorCallback(&hcan);
    CHECK(app.can_busoff_recovery_active == true);
    CHECK(app.can_busoff_recovery_start_tick == drive_busoff_tick);
    CHECK(app.can_busoff_recovery_state == (uint8_t)STATE_DISCARGE);
    CHECK(app.can_busoff_hard_fault_latched == false);
    CHECK(app.bms_state == true);

    /* Poll 90 ms later to prove the 500 ms policy remains anchored to ISR
     * event time rather than the 10 Hz task-observation time. */
    fake_tick = drive_busoff_tick + 90u;
    canbus_poll_errors(&app.board.canbus, &app);
    CHECK(app.can_busoff_recovery_start_tick == drive_busoff_tick);

    fake_tick = drive_busoff_tick +
                AMS_CAN_DISCHARGE_BUSOFF_HARD_FAULT_MS - 1u;
    sil_mark_all_heartbeats_alive(&app);
    (void)ams_heartbeat_update(&app, fake_tick);
    error_task_update(&app, fake_tick);
    CHECK(app.can_busoff_hard_fault_latched == false);
    CHECK(app.hard_fault == false);
    CHECK(app.bms_state == true);

    fake_tick++;
    sil_mark_all_heartbeats_alive(&app);
    (void)ams_heartbeat_update(&app, fake_tick);
    error_task_update(&app, fake_tick);
    CHECK(app.can_busoff_hard_fault_latched == true);
    CHECK(app.can_busoff_policy_latch_reason ==
          AMS_CAN_POLICY_LATCH_DISCHARGE_TIMEOUT);
    CHECK(app.hard_fault == true);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);

#if AMS_ENABLE_IWDG
    /* The CAN/process hard fault does not stop IWDG feeding while software is
     * alive; heartbeat loss remains the reset-worthy condition. */
    uint32_t feeds_before = app.watchdog_feed_count;
    ams_safety_watchdog_task_update(&app);
    CHECK(app.watchdog_feed_count == feeds_before + 1u);
    CHECK(app.watchdog_last_block_reason == AMS_WATCHDOG_BLOCK_NONE);
#endif

    /* The 500 ms drive grace uses unsigned elapsed time and therefore must
     * retain its exact boundary across the 32-bit RTOS tick wrap. */
    init_fake_app();
    app.state = STATE_DISCARGE;
    app.can_busoff_recovery_active = true;
    app.can_busoff_recovery_state = (uint8_t)STATE_DISCARGE;
    app.can_busoff_recovery_start_tick = UINT32_MAX - 199u;
    error_task_update_can_policy(&app,
        app.can_busoff_recovery_start_tick +
        AMS_CAN_DISCHARGE_BUSOFF_HARD_FAULT_MS - 1u);
    CHECK(app.can_busoff_hard_fault_latched == false);
    error_task_update_can_policy(&app,
        app.can_busoff_recovery_start_tick +
        AMS_CAN_DISCHARGE_BUSOFF_HARD_FAULT_MS);
    CHECK(app.can_busoff_hard_fault_latched == true);
    CHECK(app.can_busoff_policy_latch_reason ==
          AMS_CAN_POLICY_LATCH_DISCHARGE_TIMEOUT);

    /* A completion timestamp alone is not recovery proof. Model a delayed
     * pre-bus-off completion arriving after the physical BOFF while the CAN
     * task has not yet settled the old controller epoch. At the 500 ms safety
     * decision this MUST fail low rather than accepting generation 11. */
    init_fake_app();
    app.board.canbus.hcan = &hcan;
    app.state = STATE_DISCARGE;
    app.can_busoff_recovery_active = true;
    app.can_busoff_recovery_state = (uint8_t)STATE_DISCARGE;
    app.can_busoff_recovery_start_tick = 1000u;
    app.can_authority_complete_generation_baseline = 10u;
    app.board.canbus.tx_scheduler.protected_required_last_complete_generation = 11u;
    app.board.canbus.tx_scheduler.protected_required_last_complete_tick = 1001u;
    app.canbus_fault = true;
    app.can_busoff_fault = true;
    app.can_recover_pending = true;
    app.board.canbus.busoff_event_pending = true;
    app.board.canbus.tx_phase = CANBUS_TX_SETTLING;
    error_task_update_can_policy(
        &app, 1000u + AMS_CAN_DISCHARGE_BUSOFF_HARD_FAULT_MS);
    CHECK(app.can_busoff_hard_fault_latched == true);
    CHECK(app.can_busoff_policy_latch_reason ==
          AMS_CAN_POLICY_LATCH_DISCHARGE_TIMEOUT);

    /* After transport recovery settlement moves the authority baseline beyond
     * old-controller completions, a genuinely fresh 499 ms on-wire completion
     * is accepted even if the 10 Hz CAN authority observer has not run yet. */
    init_fake_app();
    app.board.canbus.hcan = &hcan;
    app.state = STATE_DISCARGE;
    app.can_busoff_recovery_active = true;
    app.can_busoff_recovery_state = (uint8_t)STATE_DISCARGE;
    app.can_busoff_recovery_start_tick = 2000u;
    app.can_authority_complete_generation_baseline = 20u;
    sil_mark_can_transport_settled_after_busoff(&app);
    app.board.canbus.tx_scheduler.protected_required_last_complete_generation = 21u;
    app.board.canbus.tx_scheduler.protected_required_last_complete_tick =
        2000u + AMS_CAN_DISCHARGE_BUSOFF_HARD_FAULT_MS - 1u;
    error_task_update_can_policy(
        &app, 2000u + AMS_CAN_DISCHARGE_BUSOFF_HARD_FAULT_MS);
    CHECK(app.can_busoff_hard_fault_latched == false);

    /* The lower-priority CAN observer may consume that same 499 ms completion
     * later and close the epoch. */
    canbus_update_authority_from_wire_completion(&app, &app.board.canbus);
    CHECK(app.can_authority_ready == true);
    CHECK(app.can_busoff_recovery_active == false);

    /* Exactly 500 ms is outside the strict recovery window. */
    init_fake_app();
    app.board.canbus.hcan = &hcan;
    app.state = STATE_DISCARGE;
    app.can_busoff_recovery_active = true;
    app.can_busoff_recovery_state = (uint8_t)STATE_DISCARGE;
    app.can_busoff_recovery_start_tick = 3000u;
    app.can_authority_complete_generation_baseline = 30u;
    sil_mark_can_transport_settled_after_busoff(&app);
    app.board.canbus.tx_scheduler.protected_required_last_complete_generation = 31u;
    app.board.canbus.tx_scheduler.protected_required_last_complete_tick =
        3000u + AMS_CAN_DISCHARGE_BUSOFF_HARD_FAULT_MS;
    error_task_update_can_policy(
        &app, 3000u + AMS_CAN_DISCHARGE_BUSOFF_HARD_FAULT_MS);
    CHECK(app.can_busoff_hard_fault_latched == true);

    /* 501 ms likewise fails and cannot be consumed later for authority. */
    init_fake_app();
    app.board.canbus.hcan = &hcan;
    app.state = STATE_DISCARGE;
    app.can_busoff_recovery_active = true;
    app.can_busoff_recovery_state = (uint8_t)STATE_DISCARGE;
    app.can_busoff_recovery_start_tick = 4000u;
    app.can_authority_complete_generation_baseline = 40u;
    sil_mark_can_transport_settled_after_busoff(&app);
    app.board.canbus.tx_scheduler.protected_required_last_complete_generation = 41u;
    app.board.canbus.tx_scheduler.protected_required_last_complete_tick =
        4000u + AMS_CAN_DISCHARGE_BUSOFF_HARD_FAULT_MS + 1u;
    canbus_update_authority_from_wire_completion(&app, &app.board.canbus);
    CHECK(app.can_authority_ready == false);
    CHECK(app.can_busoff_recovery_active == true);
    error_task_update_can_policy(
        &app, 4000u + AMS_CAN_DISCHARGE_BUSOFF_HARD_FAULT_MS + 1u);
    CHECK(app.can_busoff_hard_fault_latched == true);

    /* Same 499 ms event-time acceptance across 32-bit tick wrap, once the
     * transport recovery epoch has been settled. */
    init_fake_app();
    app.board.canbus.hcan = &hcan;
    app.state = STATE_DISCARGE;
    app.can_busoff_recovery_active = true;
    app.can_busoff_recovery_state = (uint8_t)STATE_DISCARGE;
    app.can_busoff_recovery_start_tick = UINT32_MAX - 100u;
    app.can_authority_complete_generation_baseline = 50u;
    sil_mark_can_transport_settled_after_busoff(&app);
    app.board.canbus.tx_scheduler.protected_required_last_complete_generation = 51u;
    app.board.canbus.tx_scheduler.protected_required_last_complete_tick =
        app.can_busoff_recovery_start_tick +
        AMS_CAN_DISCHARGE_BUSOFF_HARD_FAULT_MS - 1u;
    error_task_update_can_policy(
        &app, app.can_busoff_recovery_start_tick +
              AMS_CAN_DISCHARGE_BUSOFF_HARD_FAULT_MS);
    CHECK(app.can_busoff_hard_fault_latched == false);

    /* Electrical ABOM recovery is not enough. Recovery remains active until a
     * fresh required protected generation completes on the wire, then the
     * transient epoch closes. */
    init_fake_app();
    app.board.canbus.hcan = &hcan;
    app.board.canbus.started = true;
    app.board.canbus.notification_active = true;
    fake_tick = 2000u;
    sil_prepare_can_policy_ready(&app);
    app.state = STATE_DISCARGE;
    fake_can_error = HAL_CAN_ERROR_BOF;
    app.board.canbus.tx_scheduler.
        protected_required_last_complete_generation = 33u;
    canbus_poll_errors(&app.board.canbus, &app);
    CHECK(app.can_authority_complete_generation_baseline == 33u);
    /* Model an old mailbox completion that wins the abort race before recovery
     * settlement. Recovery must snapshot it so it cannot masquerade as fresh. */
    app.board.canbus.tx_scheduler.
        protected_required_last_complete_generation = 34u;
    fake_tick += 5u;
    canbus_poll_errors(&app.board.canbus, &app);
    CHECK(app.can_authority_complete_generation_baseline == 34u);
    CHECK(app.can_busoff_fault == false);
    CHECK(app.can_recover_pending == false);
    CHECK(app.can_busoff_recovery_active == true);
    CHECK(app.can_authority_ready == false);
    tx_count = 0u;
    tx_free_level = 3u;
    run_one_canbus_task_iteration(&app);
    CHECK(app.can_authority_ready == true);
    CHECK(app.can_busoff_recovery_active == false);
    CHECK(app.can_busoff_hard_fault_latched == false);

    /* Explicit bench/service recovery may clear a sticky policy latch, but it
     * must not grant authority by itself. A fresh required protected generation
     * must still complete on the wire; until then the recovery epoch is bounded. */
#if AMS_ENABLE_SERVICE_CLI
    init_fake_app();
    app.board.canbus.hcan = &hcan;
    app.board.canbus.started = true;
    app.board.canbus.notification_active = true;
    app.state = STATE_DISCARGE;
    app.can_busoff_hard_fault_latched = true;
    app.can_busoff_policy_latch_reason = AMS_CAN_POLICY_LATCH_DISCHARGE_TIMEOUT;
    app.board.canbus.tx_scheduler.
        protected_required_last_complete_generation = 77u;
    app.board.canbus.tx_latched_inhibit = true;
    app.board.canbus.tx_phase = CANBUS_TX_SETTLING;
    app.can_authority_ready = false;
    fake_tick = 2500u;
    sil_prepare_cli_capture();
    {
        char *recover_argv[] = {(char *)"can", (char *)"recover"};
        CHECK(get_can_diag(2, recover_argv) == 0);
    }
    CHECK(app.can_busoff_hard_fault_latched == false);
    CHECK(app.can_busoff_policy_latch_reason == AMS_CAN_POLICY_LATCH_NONE);
    CHECK(app.can_authority_ready == false);
    CHECK(app.can_authority_complete_generation_baseline == 77u);
    CHECK(app.can_busoff_recovery_active == false);
    CHECK(app.can_authority_refresh_pending == true);
    CHECK(app.can_busoff_recovery_state == (uint8_t)STATE_NULL);
    CHECK(strstr(cli_capture, "CAN recover: OK") != NULL);
    /* In CHARGE/BALANCE the service refresh marker must not masquerade as a
     * new physical BOFF epoch and immediately re-latch the safety policy. */
    app.state = STATE_CHARGE;
    error_task_update_can_policy(&app, fake_tick);
    CHECK(app.can_busoff_hard_fault_latched == false);
    app.state = STATE_DISCARGE;
    tx_count = 0u;
    tx_free_level = 3u;
    run_one_canbus_task_iteration(&app);
    CHECK(app.can_authority_ready == true);
    CHECK(app.can_busoff_recovery_active == false);
    CHECK(app.can_authority_refresh_pending == false);

    /* If service recovery cannot settle the controller, the repeated-bus-off
     * latch/window must remain intact. It is unsafe and diagnostically
     * misleading to partially clear those fields before settlement succeeds. */
    {
        static CAN_TypeDef stuck_can_regs;
        init_fake_app();
        memset(&stuck_can_regs, 0, sizeof(stuck_can_regs));
        stuck_can_regs.ESR = CAN_ESR_BOFF;
        app.board.canbus.hcan = &hcan;
        hcan.Instance = &stuck_can_regs;
        app.board.canbus.tx_latched_inhibit = true;
        app.board.canbus.busoff_window_start_tick = 1234u;
        app.board.canbus.busoff_window_count = AMS_CAN_BUSOFF_REPEAT_LIMIT;
        CHECK(canbus_recover(&app.board.canbus, &app) == HAL_BUSY);
        CHECK(app.board.canbus.tx_latched_inhibit == true);
        CHECK(app.board.canbus.busoff_window_start_tick == 1234u);
        CHECK(app.board.canbus.busoff_window_count ==
              AMS_CAN_BUSOFF_REPEAT_LIMIT);
        hcan.Instance = NULL;
    }
#endif

#if AMS_FAULT_INJECTION_CLI && AMS_ENABLE_SERVICE_CLI
    /* Bench CAN-bus-off injection must exercise the same event/state policy as
     * the real HAL BOFF callback, not a reduced approximation. */
    init_fake_app();
    app.board.canbus.hcan = &hcan;
    app.board.canbus.started = true;
    app.board.canbus.notification_active = true;
    app.state = STATE_CHARGE;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    fake_tick = 2750u;
    sil_prepare_cli_capture();
    {
        char *inject_argv[] = {(char *)"fault", (char *)"inject",
                               (char *)"canbusoff"};
        CHECK(get_faults(3, inject_argv) == 0);
    }
    CHECK(app.can_busoff_recovery_active == true);
    CHECK(app.can_busoff_recovery_start_tick == 2750u);
    CHECK(app.can_busoff_recovery_state == (uint8_t)STATE_CHARGE);
    CHECK(app.board.canbus.busoff_event_pending == true);
    CHECK(app.board.canbus.error_isr_pending == true);
    CHECK((app.board.canbus.error_isr_code & HAL_CAN_ERROR_BOF) != 0u);
    CHECK(app.can_busoff_hard_fault_latched == true);
    CHECK(app.can_busoff_policy_latch_reason ==
          AMS_CAN_POLICY_LATCH_CHARGE_BUSOFF);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);

    init_fake_app();
    app.board.canbus.hcan = &hcan;
    app.board.canbus.started = true;
    app.board.canbus.notification_active = true;
    app.state = STATE_DISCARGE;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    fake_tick = 2800u;
    sil_prepare_cli_capture();
    {
        char *inject_argv[] = {(char *)"fault", (char *)"inject",
                               (char *)"canbusoff"};
        CHECK(get_faults(3, inject_argv) == 0);
    }
    CHECK(app.can_busoff_recovery_state == (uint8_t)STATE_DISCARGE);
    CHECK(app.can_busoff_hard_fault_latched == false);
    CHECK(app.bms_state == true);
    error_task_update_can_policy(
        &app, 2800u + AMS_CAN_DISCHARGE_BUSOFF_HARD_FAULT_MS);
    CHECK(app.can_busoff_hard_fault_latched == true);
    CHECK(app.can_busoff_policy_latch_reason ==
          AMS_CAN_POLICY_LATCH_DISCHARGE_TIMEOUT);
#endif

    /* BALANCE has no drive-continuity exception: bus-off is immediate fail-low

     * and sticky until power cycle or explicit service recovery. */
    init_fake_app();
    app.board.canbus.hcan = &hcan;
    app.board.canbus.started = true;
    app.board.canbus.notification_active = true;
    app.state = STATE_BALANCE;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    fake_tick = 3000u;
    fake_can_error = HAL_CAN_ERROR_BOF;
    HAL_CAN_ErrorCallback(&hcan);
    CHECK(app.can_busoff_hard_fault_latched == true);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);
    canbus_poll_errors(&app.board.canbus, &app);
    CHECK(app.can_busoff_hard_fault_latched == true);
    CHECK(app.can_busoff_policy_latch_reason ==
          AMS_CAN_POLICY_LATCH_BALANCE_BUSOFF);
    CHECK(app.bms_state == false);
}
