/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: contactor monitor.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

static ams_air_monitor_config_t air_test_config(void)
{
    ams_air_monitor_config_t config = {
        .command_timeout_ms = 50u,
        .contact_sample_timeout_ms = 25u,
        .voltage_sample_timeout_ms = 25u,
        .max_sample_skew_ms = 5u,
        .debounce_ms = 2u,
        .pos_make_timeout_ms = 10u,
        .pos_release_timeout_ms = 10u,
        .neg_make_timeout_ms = 10u,
        .neg_release_timeout_ms = 10u,
        .precharge_make_timeout_ms = 10u,
        .precharge_release_timeout_ms = 10u,
        .precharge_max_ms = 40u,
        .run_voltage_settle_ms = 5u,
        .bus_discharge_timeout_ms = 5u,
        .minimum_pack_voltage_mv = 100000u,
        .open_bus_max_mv = 5000u,
        .precharge_complete_min_permille = 850u,
        .run_bus_min_permille = 850u,
        .run_bus_max_permille = 1100u,
        .require_precharge_aux = true,
        .require_bus_voltage = true
    };
    return config;
}

static ams_air_monitor_inputs_t air_test_inputs(uint32_t now,
                                                ams_air_phase_t phase,
                                                ams_air_contact_state_t pos,
                                                ams_air_contact_state_t neg,
                                                ams_air_contact_state_t precharge,
                                                uint32_t load_mv)
{
    ams_air_monitor_inputs_t inputs = {0};
    inputs.now_tick = now;
    inputs.command.valid = true;
    inputs.command.phase = phase;
    inputs.command.update_tick = now;
    inputs.pos_aux.valid = true;
    inputs.pos_aux.state = pos;
    inputs.pos_aux.update_tick = now;
    inputs.neg_aux.valid = true;
    inputs.neg_aux.state = neg;
    inputs.neg_aux.update_tick = now;
    inputs.precharge_aux.valid = true;
    inputs.precharge_aux.state = precharge;
    inputs.precharge_aux.update_tick = now;
    inputs.pack_voltage.valid = true;
    inputs.pack_voltage.millivolts = 400000u;
    inputs.pack_voltage.update_tick = now;
    inputs.load_voltage.valid = true;
    inputs.load_voltage.millivolts = load_mv;
    inputs.load_voltage.update_tick = now;
    return inputs;
}

static void air_test_refresh(ams_air_monitor_inputs_t *inputs, uint32_t now)
{
    CHECK(inputs != NULL);
    inputs->now_tick = now;
    inputs->command.update_tick = now;
    inputs->pos_aux.update_tick = now;
    inputs->neg_aux.update_tick = now;
    inputs->precharge_aux.update_tick = now;
    inputs->pack_voltage.update_tick = now;
    inputs->load_voltage.update_tick = now;
}

static void test_air_feedback_scaffold(void)
{
    ams_air_monitor_t monitor;
    ams_air_monitor_config_t config = air_test_config();
    ams_air_monitor_inputs_t inputs;

    memset(&monitor, 0xA5, sizeof(monitor));
    ams_air_monitor_init(&monitor, false);
    CHECK(monitor.feature_enabled == false);
    CHECK(monitor.feedback_valid == false);
    CHECK(monitor.fault == false);
    CHECK(monitor.reason == AMS_AIR_FAULT_FEATURE_DISABLED);
    CHECK(!ams_air_monitor_ready(&monitor));

    ams_air_monitor_init(&monitor, true);
    CHECK(monitor.feature_enabled == true);
    CHECK(monitor.feedback_valid == false);
    CHECK(monitor.fault == true);
    CHECK(monitor.reason == AMS_AIR_FAULT_WAITING_FOR_INPUTS);
    CHECK(!ams_air_monitor_ready(&monitor));

    CHECK(ams_air_monitor_config_valid(&config));
    CHECK(!ams_air_monitor_config_valid(NULL));
    CHECK(ams_air_monitor_schedule_valid(&config, 2u, 5u));
    CHECK(!ams_air_monitor_schedule_valid(&config, 0u, 5u));
    CHECK(!ams_air_monitor_schedule_valid(&config, 6u, 5u));
    CHECK(!ams_air_monitor_schedule_valid(&config, 2u, 6u));
    CHECK(!ams_air_monitor_schedule_valid(NULL, 2u, 5u));

    /* Every physical deadline must be reachable by the selected task and
     * publication schedule, including open-bus discharge. */
    config.bus_discharge_timeout_ms = 4u;
    CHECK(!ams_air_monitor_schedule_valid(&config, 2u, 5u));
    config.bus_discharge_timeout_ms = 5u;

    /* A fresh contact edge may take one evaluation to observe plus one or more
     * evaluations to satisfy debounce. Reject a schedule that would time out
     * before even an immediate hardware transition can be debounced. */
    config.pos_make_timeout_ms = 3u;
    CHECK(ams_air_monitor_config_valid(&config));
    CHECK(!ams_air_monitor_schedule_valid(&config, 2u, 3u));
    config.pos_make_timeout_ms = 10u;
    CHECK(ams_air_monitor_schedule_valid(&config, 2u, 5u));

    config.command_timeout_ms = 0u;
    CHECK(!ams_air_monitor_config_valid(&config));

    /* A GPIO-only two-contactor revision is representable without fabricating
     * precharge-AUX or voltage samples. Precharge duration remains mandatory. */
    config = air_test_config();
    config.require_precharge_aux = false;
    config.require_bus_voltage = false;
    config.precharge_make_timeout_ms = 0u;
    config.precharge_release_timeout_ms = 0u;
    config.voltage_sample_timeout_ms = 0u;
    config.run_voltage_settle_ms = 0u;
    config.bus_discharge_timeout_ms = 0u;
    config.minimum_pack_voltage_mv = 0u;
    config.open_bus_max_mv = 0u;
    config.precharge_complete_min_permille = 0u;
    config.run_bus_min_permille = 0u;
    config.run_bus_max_permille = 0u;
    CHECK(ams_air_monitor_config_valid(&config));

    inputs = air_test_inputs(100u,
                             AMS_AIR_PHASE_OFF,
                             AMS_AIR_CONTACT_OPEN,
                             AMS_AIR_CONTACT_OPEN,
                             AMS_AIR_CONTACT_OPEN,
                             0u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 102u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.feedback_valid == true);
    CHECK(monitor.boot_open_verified == true);
    CHECK(ams_air_monitor_ready(&monitor));

    config.command_timeout_ms = 0u;
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.fault == true);
    CHECK(monitor.reason == AMS_AIR_FAULT_CONFIG_INVALID);
    CHECK(!ams_air_monitor_ready(&monitor));
    CHECK(strcmp(ams_air_phase_str(AMS_AIR_PHASE_PRECHARGE), "precharge") == 0);
    CHECK(strcmp(ams_air_contact_state_str(AMS_AIR_CONTACT_LINE_FAULT), "line_fault") == 0);
    CHECK(strcmp(ams_air_fault_reason_str(AMS_AIR_FAULT_POS_WELDED), "air_pos_welded") == 0);
    CHECK(!ams_air_monitor_ready(NULL));
    ams_air_monitor_init(NULL, true);
    ams_air_monitor_step(NULL, NULL, NULL);
    CHECK(!ams_air_monitor_request_clear(NULL, NULL, NULL));
}

static void test_air_monitor_nominal_sequence_and_weld_clear(void)
{
    ams_air_monitor_t monitor;
    ams_air_monitor_config_t config = air_test_config();
    ams_air_monitor_inputs_t inputs = air_test_inputs(100u,
                                                      AMS_AIR_PHASE_OFF,
                                                      AMS_AIR_CONTACT_OPEN,
                                                      AMS_AIR_CONTACT_OPEN,
                                                      AMS_AIR_CONTACT_OPEN,
                                                      0u);

    ams_air_monitor_init(&monitor, true);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.transition_pending == true);
    CHECK(monitor.permit == false);
    CHECK(monitor.boot_open_verified == false);

    air_test_refresh(&inputs, 102u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.feedback_valid == true);
    CHECK(monitor.transition_pending == true); /* bus-discharge proof pending */
    CHECK(monitor.boot_open_verified == false);

    air_test_refresh(&inputs, 105u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.steady_state_valid == true);
    CHECK(monitor.boot_open_verified == true);
    CHECK(ams_air_monitor_ready(&monitor));

    inputs.command.phase = AMS_AIR_PHASE_PRECHARGE;
    air_test_refresh(&inputs, 110u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.transition_pending == true);
    CHECK(monitor.permit == true);
    CHECK(monitor.fault == false);

    inputs.neg_aux.state = AMS_AIR_CONTACT_CLOSED;
    inputs.precharge_aux.state = AMS_AIR_CONTACT_CLOSED;
    inputs.load_voltage.millivolts = 100000u;
    air_test_refresh(&inputs, 111u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 113u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.steady_state_valid == true);
    CHECK(monitor.precharge_complete == false);
    CHECK(ams_air_monitor_ready(&monitor));

    inputs.load_voltage.millivolts = 360000u;
    air_test_refresh(&inputs, 120u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.precharge_complete == true);
    CHECK(ams_air_monitor_ready(&monitor));

    inputs.command.phase = AMS_AIR_PHASE_RUN;
    air_test_refresh(&inputs, 121u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.transition_pending == true);
    CHECK(monitor.permit == true);

    inputs.pos_aux.state = AMS_AIR_CONTACT_CLOSED;
    inputs.precharge_aux.state = AMS_AIR_CONTACT_OPEN;
    air_test_refresh(&inputs, 122u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 124u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.transition_pending == true); /* RUN voltage settle time */
    CHECK(monitor.permit == true);
    air_test_refresh(&inputs, 126u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.steady_state_valid == true);
    CHECK(monitor.bus_plausible == true);
    CHECK(ams_air_monitor_ready(&monitor));

    /* A shutdown transition does not fault while the manufacturer-qualified
     * release interval is still open. */
    inputs.command.phase = AMS_AIR_PHASE_SHUTDOWN;
    inputs.load_voltage.millivolts = 0u;
    air_test_refresh(&inputs, 130u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 139u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.fault == false);
    CHECK(monitor.transition_pending == true);
    CHECK(monitor.permit == false);
    CHECK(!ams_air_monitor_ready(&monitor));

    air_test_refresh(&inputs, 140u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.fault == true);
    CHECK(monitor.fault_latched == true);
    CHECK((monitor.latched_fault_mask & AMS_AIR_FAULT_BIT_POS_CONTACT) != 0u);
    CHECK((monitor.latched_fault_mask & AMS_AIR_FAULT_BIT_NEG_CONTACT) != 0u);
    CHECK(monitor.reason == AMS_AIR_FAULT_POS_WELDED);
    CHECK(!ams_air_monitor_ready(&monitor));

    /* Latches cannot be cleared while either contact remains closed. */
    CHECK(!ams_air_monitor_request_clear(&monitor, &config, &inputs));

    inputs.pos_aux.state = AMS_AIR_CONTACT_OPEN;
    inputs.neg_aux.state = AMS_AIR_CONTACT_OPEN;
    inputs.load_voltage.millivolts = 200000u;
    air_test_refresh(&inputs, 141u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 143u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK((monitor.active_fault_mask & AMS_AIR_FAULT_BIT_BUS_VOLTAGE) != 0u);
    CHECK(!ams_air_monitor_request_clear(&monitor, &config, &inputs));

    inputs.load_voltage.millivolts = 0u;
    air_test_refresh(&inputs, 144u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.active_fault_mask == 0u);
    CHECK(monitor.fault_latched == true);
    CHECK(ams_air_monitor_request_clear(&monitor, &config, &inputs));
    CHECK(monitor.fault == false);
    CHECK(monitor.fault_latched == false);
    CHECK(monitor.latched_fault_mask == 0u);
    CHECK(monitor.permit == false);
    CHECK(!ams_air_monitor_ready(&monitor));

    /* Clearing in SHUTDOWN removes the evidence only. OFF is the explicit
     * re-arm boundary, and still requires the open/bus-safe proof. */
    inputs.command.phase = AMS_AIR_PHASE_OFF;
    air_test_refresh(&inputs, 145u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(!ams_air_monitor_ready(&monitor));
    air_test_refresh(&inputs, 150u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(ams_air_monitor_ready(&monitor));
}

static void test_air_monitor_shutdown_rearm_and_live_precharge_proof(void)
{
    ams_air_monitor_t monitor;
    ams_air_monitor_config_t config = air_test_config();
    ams_air_monitor_inputs_t inputs = air_test_inputs(100u,
                                                      AMS_AIR_PHASE_OFF,
                                                      AMS_AIR_CONTACT_OPEN,
                                                      AMS_AIR_CONTACT_OPEN,
                                                      AMS_AIR_CONTACT_OPEN,
                                                      0u);

    /* Establish the only valid starting point: a fresh, debounced, discharged
     * all-open state. */
    ams_air_monitor_init(&monitor, true);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 102u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 105u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(ams_air_monitor_ready(&monitor));

    /* SHUTDOWN is a non-permitting terminal state. Reaching a proven open
     * state must not automatically reassert BMS_OK; the command owner must
     * explicitly pass through OFF before another close sequence. */
    inputs.command.phase = AMS_AIR_PHASE_SHUTDOWN;
    air_test_refresh(&inputs, 110u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 115u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.steady_state_valid == true);
    CHECK(monitor.permit == false);
    CHECK(!ams_air_monitor_ready(&monitor));

    /* A controlled clear may erase a diagnosed latch in SHUTDOWN, but it must
     * not itself be an authorization/re-arm action. */
    CHECK(ams_air_monitor_request_clear(&monitor, &config, &inputs));
    CHECK(monitor.permit == false);
    CHECK(!ams_air_monitor_ready(&monitor));

    /* SHUTDOWN -> PRECHARGE bypasses the explicit OFF re-arm and is therefore
     * a persistent sequencing fault. */
    inputs.command.phase = AMS_AIR_PHASE_PRECHARGE;
    air_test_refresh(&inputs, 116u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.fault_latched == true);
    CHECK((monitor.latched_fault_mask & AMS_AIR_FAULT_BIT_TRANSITION) != 0u);
    CHECK(!ams_air_monitor_ready(&monitor));

    /* Rebuild a valid sequence and prove that PRECHARGE -> RUN uses voltage
     * proof from the current transition snapshot, not a stale success bit from
     * the prior monitor cycle. */
    inputs = air_test_inputs(200u,
                             AMS_AIR_PHASE_OFF,
                             AMS_AIR_CONTACT_OPEN,
                             AMS_AIR_CONTACT_OPEN,
                             AMS_AIR_CONTACT_OPEN,
                             0u);
    ams_air_monitor_init(&monitor, true);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 202u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 205u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(ams_air_monitor_ready(&monitor));

    inputs.command.phase = AMS_AIR_PHASE_PRECHARGE;
    inputs.neg_aux.state = AMS_AIR_CONTACT_CLOSED;
    inputs.precharge_aux.state = AMS_AIR_CONTACT_CLOSED;
    inputs.load_voltage.millivolts = 360000u;
    air_test_refresh(&inputs, 210u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 212u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.steady_state_valid == true);
    CHECK(monitor.precharge_complete == true);

    inputs.command.phase = AMS_AIR_PHASE_RUN;
    inputs.pos_aux.state = AMS_AIR_CONTACT_CLOSED;
    inputs.precharge_aux.state = AMS_AIR_CONTACT_OPEN;
    inputs.load_voltage.millivolts = 0u;
    air_test_refresh(&inputs, 213u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.fault_latched == true);
    CHECK(monitor.reason == AMS_AIR_FAULT_PRECHARGE_INCOMPLETE);
    CHECK(monitor.permit == false);
    CHECK(!ams_air_monitor_ready(&monitor));
}

static void air_test_prime_steady_monitor(ams_air_monitor_t *monitor,
                                          ams_air_phase_t phase)
{
    ams_air_contact_state_t pos = AMS_AIR_CONTACT_OPEN;
    ams_air_contact_state_t neg = AMS_AIR_CONTACT_OPEN;
    ams_air_contact_state_t precharge = AMS_AIR_CONTACT_OPEN;

    CHECK(monitor != NULL);
    if(phase == AMS_AIR_PHASE_PRECHARGE)
    {
        neg = AMS_AIR_CONTACT_CLOSED;
        precharge = AMS_AIR_CONTACT_CLOSED;
    }
    else if(phase == AMS_AIR_PHASE_RUN)
    {
        pos = AMS_AIR_CONTACT_CLOSED;
        neg = AMS_AIR_CONTACT_CLOSED;
    }

    ams_air_monitor_init(monitor, true);
    monitor->configuration_valid = true;
    monitor->command_valid = true;
    monitor->feedback_valid = true;
    monitor->voltage_valid = true;
    monitor->steady_state_valid = true;
    monitor->transition_authorized = (phase != AMS_AIR_PHASE_SHUTDOWN);
    monitor->boot_open_verified = true;
    monitor->permit = (phase != AMS_AIR_PHASE_SHUTDOWN);
    monitor->fault = false;
    monitor->fault_latched = false;
    monitor->phase = phase;
    monitor->previous_phase = phase;
    monitor->phase_initialized = true;
    monitor->pos_aux = pos;
    monitor->neg_aux = neg;
    monitor->precharge_aux = precharge;
    monitor->pos_filter = (ams_air_debounce_state_t){
        .candidate_valid = true,
        .debounced_valid = true,
        .candidate = pos,
        .debounced = pos,
        .candidate_since_tick = 0u
    };
    monitor->neg_filter = (ams_air_debounce_state_t){
        .candidate_valid = true,
        .debounced_valid = true,
        .candidate = neg,
        .debounced = neg,
        .candidate_since_tick = 0u
    };
    monitor->precharge_filter = (ams_air_debounce_state_t){
        .candidate_valid = true,
        .debounced_valid = true,
        .candidate = precharge,
        .debounced = precharge,
        .candidate_since_tick = 0u
    };
}

static void test_air_monitor_transition_state_space_and_stale_recovery(void)
{
    static const ams_air_phase_t phases[4] = {
        AMS_AIR_PHASE_OFF,
        AMS_AIR_PHASE_PRECHARGE,
        AMS_AIR_PHASE_RUN,
        AMS_AIR_PHASE_SHUTDOWN
    };
    static const bool allowed[4][4] = {
        /* to: OFF,  PRECHARGE, RUN,  SHUTDOWN */
        { true,  true,       false, true  }, /* OFF */
        { true,  true,       true,  true  }, /* PRECHARGE */
        { true,  false,      true,  true  }, /* RUN */
        { true,  false,      false, true  }  /* SHUTDOWN */
    };
    ams_air_monitor_config_t config = air_test_config();

    /* Exhaust every edge in the four-state transition graph with zero
     * debounce and no optional sensors. This independently checks that adding
     * a future phase cannot accidentally create a close-sequence bypass. */
    config.require_precharge_aux = false;
    config.require_bus_voltage = false;
    config.debounce_ms = 0u;
    config.precharge_make_timeout_ms = 0u;
    config.precharge_release_timeout_ms = 0u;
    config.voltage_sample_timeout_ms = 0u;
    config.run_voltage_settle_ms = 0u;
    config.bus_discharge_timeout_ms = 0u;
    config.minimum_pack_voltage_mv = 0u;
    config.open_bus_max_mv = 0u;
    config.precharge_complete_min_permille = 0u;
    config.run_bus_min_permille = 0u;
    config.run_bus_max_permille = 0u;
    CHECK(ams_air_monitor_config_valid(&config));

    for(unsigned int from = 0u; from < 4u; from++)
    {
        for(unsigned int to = 0u; to < 4u; to++)
        {
            ams_air_monitor_t monitor;
            ams_air_contact_state_t pos = AMS_AIR_CONTACT_OPEN;
            ams_air_contact_state_t neg = AMS_AIR_CONTACT_OPEN;
            ams_air_monitor_inputs_t inputs;

            if(phases[to] == AMS_AIR_PHASE_PRECHARGE)
            {
                neg = AMS_AIR_CONTACT_CLOSED;
            }
            else if(phases[to] == AMS_AIR_PHASE_RUN)
            {
                pos = AMS_AIR_CONTACT_CLOSED;
                neg = AMS_AIR_CONTACT_CLOSED;
            }

            air_test_prime_steady_monitor(&monitor, phases[from]);
            inputs = air_test_inputs(100u + (from * 10u) + to,
                                     phases[to],
                                     pos,
                                     neg,
                                     AMS_AIR_CONTACT_OPEN,
                                     0u);
            monitor.phase_start_tick = inputs.now_tick;
            ams_air_monitor_step(&monitor, &config, &inputs);

            if(allowed[from][to])
            {
                if(monitor.fault_latched)
                {
                    fprintf(stderr,
                            "AIR transition matrix unexpected latch from=%u to=%u reason=%u mask=0x%08lx\n",
                            from,
                            to,
                            (unsigned int)monitor.reason,
                            (unsigned long)monitor.latched_fault_mask);
                }
                CHECK(monitor.fault_latched == false);
                CHECK(monitor.active_fault_mask == 0u);
                if(phases[to] == AMS_AIR_PHASE_SHUTDOWN)
                {
                    CHECK(monitor.permit == false);
                    CHECK(!ams_air_monitor_ready(&monitor));
                }
                else
                {
                    CHECK(ams_air_monitor_ready(&monitor));
                }
            }
            else
            {
                CHECK(monitor.fault_latched == true);
                CHECK((monitor.latched_fault_mask &
                       AMS_AIR_FAULT_BIT_TRANSITION) != 0u);
                CHECK(!ams_air_monitor_ready(&monitor));
            }
        }
    }

    /* Once operation is energized, a source that exceeds its reviewed
     * freshness timeout has already caused BMS_OK to drop. It must remain
     * latched through same-phase data recovery and require verified open/clear
     * handling, rather than reasserting while the AIRs may be moving. */
    {
        ams_air_monitor_t monitor;
        ams_air_monitor_inputs_t inputs = air_test_inputs(500u,
                                                          AMS_AIR_PHASE_RUN,
                                                          AMS_AIR_CONTACT_CLOSED,
                                                          AMS_AIR_CONTACT_CLOSED,
                                                          AMS_AIR_CONTACT_OPEN,
                                                          400000u);
        air_test_prime_steady_monitor(&monitor, AMS_AIR_PHASE_RUN);
        inputs.command.update_tick =
            inputs.now_tick - config.command_timeout_ms - 1u;
        ams_air_monitor_step(&monitor, &config, &inputs);
        CHECK(monitor.reason == AMS_AIR_FAULT_COMMAND_STALE);
        CHECK(monitor.fault_latched == true);
        CHECK(!ams_air_monitor_ready(&monitor));

        air_test_refresh(&inputs, 501u);
        ams_air_monitor_step(&monitor, &config, &inputs);
        CHECK(monitor.active_fault_mask == 0u);
        CHECK(monitor.fault_latched == true);
        CHECK(monitor.permit == false);
        CHECK(!ams_air_monitor_ready(&monitor));
    }

    {
        ams_air_monitor_t monitor;
        ams_air_monitor_inputs_t inputs = air_test_inputs(600u,
                                                          AMS_AIR_PHASE_RUN,
                                                          AMS_AIR_CONTACT_CLOSED,
                                                          AMS_AIR_CONTACT_CLOSED,
                                                          AMS_AIR_CONTACT_OPEN,
                                                          400000u);
        air_test_prime_steady_monitor(&monitor, AMS_AIR_PHASE_RUN);
        monitor.phase_start_tick = inputs.now_tick;
        inputs.pos_aux.update_tick =
            inputs.now_tick - config.max_sample_skew_ms - 1u;
        ams_air_monitor_step(&monitor, &config, &inputs);
        CHECK(monitor.reason == AMS_AIR_FAULT_SAMPLE_INCOHERENT);
        CHECK((monitor.latched_fault_mask &
               AMS_AIR_FAULT_BIT_SAMPLE_INCOHERENT) != 0u);
        CHECK(monitor.fault_latched == true);
        CHECK(monitor.permit == false);
        CHECK(!ams_air_monitor_ready(&monitor));
    }

    /* Retaining authority through a close transition requires the complete
     * prior ready predicate. A corrupted/inconsistent mask may not be ignored
     * merely because the permit/fault booleans still look healthy. */
    {
        ams_air_monitor_t monitor;
        ams_air_monitor_inputs_t inputs = air_test_inputs(
            700u,
            AMS_AIR_PHASE_PRECHARGE,
            AMS_AIR_CONTACT_OPEN,
            AMS_AIR_CONTACT_CLOSED,
            AMS_AIR_CONTACT_CLOSED,
            360000u);

        air_test_prime_steady_monitor(&monitor, AMS_AIR_PHASE_OFF);
        monitor.active_fault_mask = AMS_AIR_FAULT_BIT_COMMAND;
        ams_air_monitor_step(&monitor, &config, &inputs);
        CHECK(monitor.fault_latched == true);
        CHECK(monitor.reason == AMS_AIR_FAULT_REARM_REQUIRED);
        CHECK(monitor.permit == false);
        CHECK(!ams_air_monitor_ready(&monitor));
    }
}

static void test_air_monitor_ready_snapshot_integrity(void)
{
    ams_air_monitor_t monitor;

    air_test_prime_steady_monitor(&monitor, AMS_AIR_PHASE_RUN);
    CHECK(ams_air_monitor_ready(&monitor));

    monitor.phase = AMS_AIR_PHASE_SHUTDOWN;
    CHECK(!ams_air_monitor_ready(&monitor));
    monitor.phase = AMS_AIR_PHASE_RUN;

    monitor.active_fault_mask = AMS_AIR_FAULT_BIT_COMMAND;
    CHECK(!ams_air_monitor_ready(&monitor));
    monitor.active_fault_mask = 0u;

    monitor.transition_authorized = false;
    CHECK(!ams_air_monitor_ready(&monitor));
    monitor.transition_authorized = true;

    monitor.steady_state_valid = false;
    monitor.transition_pending = false;
    CHECK(!ams_air_monitor_ready(&monitor));
    monitor.transition_pending = true;
    CHECK(ams_air_monitor_ready(&monitor));

    monitor.boot_open_verified = false;
    CHECK(!ams_air_monitor_ready(&monitor));
}

static void test_air_monitor_faults_freshness_and_tick_wrap(void)
{
    ams_air_monitor_t monitor;
    ams_air_monitor_config_t config = air_test_config();
    ams_air_monitor_inputs_t inputs = air_test_inputs(10u,
                                                      AMS_AIR_PHASE_RUN,
                                                      AMS_AIR_CONTACT_CLOSED,
                                                      AMS_AIR_CONTACT_CLOSED,
                                                      AMS_AIR_CONTACT_OPEN,
                                                      400000u);

    /* A reboot into RUN cannot trust already-closed contacts. A verified
     * all-open state is mandatory before the close sequence is authorized. */
    ams_air_monitor_init(&monitor, true);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 12u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.reason == AMS_AIR_FAULT_BOOT_OPEN_NOT_VERIFIED);
    CHECK((monitor.active_fault_mask & AMS_AIR_FAULT_BIT_BOOT_OPEN) != 0u);
    CHECK(!ams_air_monitor_ready(&monitor));

    /* Stale command and contact samples are immediate, recoverable inhibits. */
    inputs.command.phase = AMS_AIR_PHASE_OFF;
    inputs.pos_aux.state = AMS_AIR_CONTACT_OPEN;
    inputs.neg_aux.state = AMS_AIR_CONTACT_OPEN;
    inputs.load_voltage.millivolts = 0u;
    air_test_refresh(&inputs, 20u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 22u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 25u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.boot_open_verified == true);

    inputs.now_tick = 76u;
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.reason == AMS_AIR_FAULT_COMMAND_STALE);
    CHECK(monitor.fault_latched == false);

    air_test_refresh(&inputs, 77u);
    inputs.pos_aux.update_tick = 51u;
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.reason == AMS_AIR_FAULT_INPUT_STALE);
    CHECK(monitor.fault_latched == false);

    air_test_refresh(&inputs, 78u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(ams_air_monitor_ready(&monitor));

    inputs.now_tick = 79u;
    inputs.command.update_tick = 79u;
    inputs.pos_aux.update_tick = 79u;
    inputs.neg_aux.update_tick = 79u;
    inputs.precharge_aux.update_tick = 79u;
    inputs.pack_voltage.update_tick = 53u;
    inputs.load_voltage.update_tick = 79u;
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.reason == AMS_AIR_FAULT_VOLTAGE_STALE);
    CHECK(monitor.fault_latched == false);

    air_test_refresh(&inputs, 79u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(ams_air_monitor_ready(&monitor));

    /* Individually fresh samples can still be unsafe as one decision if their
     * timestamps exceed the reviewed cross-snapshot skew. OFF recovers after a
     * coherent refresh because no contact is energized. */
    air_test_refresh(&inputs, 80u);
    inputs.pos_aux.update_tick =
        inputs.now_tick - config.max_sample_skew_ms - 1u;
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.reason == AMS_AIR_FAULT_SAMPLE_INCOHERENT);
    CHECK((monitor.active_fault_mask &
           AMS_AIR_FAULT_BIT_SAMPLE_INCOHERENT) != 0u);
    CHECK(monitor.fault_latched == false);
    CHECK(!ams_air_monitor_ready(&monitor));
    air_test_refresh(&inputs, 81u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(ams_air_monitor_ready(&monitor));

    /* A direct OFF -> RUN command bypasses precharge and is latched. */
    inputs.command.phase = AMS_AIR_PHASE_RUN;
    air_test_refresh(&inputs, 82u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.reason == AMS_AIR_FAULT_INVALID_TRANSITION);
    CHECK((monitor.latched_fault_mask & AMS_AIR_FAULT_BIT_TRANSITION) != 0u);

    /* Return to a proven all-open state before an explicit clear. */
    inputs.command.phase = AMS_AIR_PHASE_OFF;
    air_test_refresh(&inputs, 83u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 88u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(ams_air_monitor_request_clear(&monitor, &config, &inputs));

    /* Missing close feedback after the configured deadline is latched. */
    inputs.command.phase = AMS_AIR_PHASE_PRECHARGE;
    air_test_refresh(&inputs, 90u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 100u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK((monitor.latched_fault_mask & AMS_AIR_FAULT_BIT_NEG_CONTACT) != 0u);
    CHECK((monitor.latched_fault_mask & AMS_AIR_FAULT_BIT_PRECHARGE_CONTACT) != 0u);

    /* RUN cannot bypass completion of the preceding steady Precharge state. */
    ams_air_monitor_init(&monitor, true);
    inputs = air_test_inputs(110u,
                             AMS_AIR_PHASE_OFF,
                             AMS_AIR_CONTACT_OPEN,
                             AMS_AIR_CONTACT_OPEN,
                             AMS_AIR_CONTACT_OPEN,
                             0u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 112u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 115u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    inputs.command.phase = AMS_AIR_PHASE_PRECHARGE;
    inputs.neg_aux.state = AMS_AIR_CONTACT_CLOSED;
    inputs.precharge_aux.state = AMS_AIR_CONTACT_CLOSED;
    inputs.load_voltage.millivolts = 100000u;
    air_test_refresh(&inputs, 120u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 122u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.steady_state_valid == true);
    CHECK(monitor.precharge_complete == false);
    inputs.command.phase = AMS_AIR_PHASE_RUN;
    air_test_refresh(&inputs, 123u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.reason == AMS_AIR_FAULT_PRECHARGE_INCOMPLETE);
    CHECK((monitor.latched_fault_mask & AMS_AIR_FAULT_BIT_TRANSITION) != 0u);
    CHECK(!ams_air_monitor_ready(&monitor));

    /* A supervised line fault has its own persistent diagnostic. */
    ams_air_monitor_init(&monitor, true);
    inputs = air_test_inputs(200u,
                             AMS_AIR_PHASE_OFF,
                             AMS_AIR_CONTACT_LINE_FAULT,
                             AMS_AIR_CONTACT_OPEN,
                             AMS_AIR_CONTACT_OPEN,
                             0u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 202u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.reason == AMS_AIR_FAULT_LINE_SUPERVISION);
    CHECK((monitor.latched_fault_mask & AMS_AIR_FAULT_BIT_LINE_SUPERVISION) != 0u);

    /* Unsafely high load-side voltage after the discharge deadline is latched
     * even when every auxiliary contact reports open. */
    ams_air_monitor_init(&monitor, true);
    inputs = air_test_inputs(300u,
                             AMS_AIR_PHASE_OFF,
                             AMS_AIR_CONTACT_OPEN,
                             AMS_AIR_CONTACT_OPEN,
                             AMS_AIR_CONTACT_OPEN,
                             200000u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 302u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 305u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.reason == AMS_AIR_FAULT_BUS_VOLTAGE_PLAUSIBILITY);
    CHECK((monitor.latched_fault_mask & AMS_AIR_FAULT_BIT_BUS_VOLTAGE) != 0u);

    /* Remaining in PRECHARGE beyond the reviewed maximum is a latched
     * sequencing fault even if the bus has reached the completion ratio. */
    ams_air_monitor_init(&monitor, true);
    inputs = air_test_inputs(400u,
                             AMS_AIR_PHASE_OFF,
                             AMS_AIR_CONTACT_OPEN,
                             AMS_AIR_CONTACT_OPEN,
                             AMS_AIR_CONTACT_OPEN,
                             0u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 402u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 405u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.boot_open_verified == true);
    inputs.command.phase = AMS_AIR_PHASE_PRECHARGE;
    inputs.neg_aux.state = AMS_AIR_CONTACT_CLOSED;
    inputs.precharge_aux.state = AMS_AIR_CONTACT_CLOSED;
    inputs.load_voltage.millivolts = 360000u;
    air_test_refresh(&inputs, 410u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 412u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.precharge_complete == true);
    air_test_refresh(&inputs, 449u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.fault == false);
    air_test_refresh(&inputs, 450u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.reason == AMS_AIR_FAULT_PRECHARGE_TIMEOUT);
    CHECK((monitor.latched_fault_mask & AMS_AIR_FAULT_BIT_PRECHARGE_TIMEOUT) != 0u);

    /* All ages and deadlines use unsigned subtraction and survive tick wrap. */
    ams_air_monitor_init(&monitor, true);
    inputs = air_test_inputs(UINT32_MAX - 2u,
                             AMS_AIR_PHASE_OFF,
                             AMS_AIR_CONTACT_OPEN,
                             AMS_AIR_CONTACT_OPEN,
                             AMS_AIR_CONTACT_OPEN,
                             0u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    air_test_refresh(&inputs, 0u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.feedback_valid == true);
    CHECK(monitor.boot_open_verified == false);
    air_test_refresh(&inputs, 2u);
    ams_air_monitor_step(&monitor, &config, &inputs);
    CHECK(monitor.boot_open_verified == true);
    CHECK(ams_air_monitor_ready(&monitor));
}

static uint32_t air_test_rng_next(uint32_t *state)
{
    *state = (*state * 1664525u) + 1013904223u;
    return *state;
}

static void test_air_monitor_seeded_invariants(void)
{
    ams_air_monitor_t monitor;
    ams_air_monitor_config_t config = air_test_config();
    ams_air_monitor_inputs_t inputs = air_test_inputs(0u,
                                                      AMS_AIR_PHASE_OFF,
                                                      AMS_AIR_CONTACT_OPEN,
                                                      AMS_AIR_CONTACT_OPEN,
                                                      AMS_AIR_CONTACT_OPEN,
                                                      0u);
    uint32_t rng = 0xA17C0DEu;

    ams_air_monitor_init(&monitor, true);
    for(uint32_t cycle = 0u; cycle < AMS_HOST_LONG_FUZZ_CYCLES; cycle++)
    {
        uint32_t r = air_test_rng_next(&rng);
        inputs.now_tick += (r & 0x0Fu);
        inputs.command.valid = ((r & (1u << 4)) == 0u);
        inputs.command.phase = (ams_air_phase_t)((r >> 5) % 6u);
        inputs.pos_aux.valid = ((r & (1u << 8)) == 0u);
        inputs.neg_aux.valid = ((r & (1u << 9)) == 0u);
        inputs.precharge_aux.valid = ((r & (1u << 10)) == 0u);
        inputs.pos_aux.state = (ams_air_contact_state_t)((r >> 11) % 5u);
        inputs.neg_aux.state = (ams_air_contact_state_t)((r >> 14) % 5u);
        inputs.precharge_aux.state = (ams_air_contact_state_t)((r >> 17) % 5u);
        inputs.pack_voltage.valid = ((r & (1u << 20)) == 0u);
        inputs.load_voltage.valid = ((r & (1u << 21)) == 0u);
        inputs.pack_voltage.millivolts = 300000u + (r % 150001u);
        inputs.load_voltage.millivolts = (r >> 3) % 500001u;

        inputs.command.update_tick = inputs.now_tick - ((r >> 22) & 0x3Fu);
        inputs.pos_aux.update_tick = inputs.now_tick - ((r >> 12) & 0x1Fu);
        inputs.neg_aux.update_tick = inputs.now_tick - ((r >> 15) & 0x1Fu);
        inputs.precharge_aux.update_tick = inputs.now_tick - ((r >> 18) & 0x1Fu);
        inputs.pack_voltage.update_tick = inputs.now_tick - ((r >> 7) & 0x1Fu);
        inputs.load_voltage.update_tick = inputs.now_tick - ((r >> 2) & 0x1Fu);

        ams_air_monitor_step(&monitor, &config, &inputs);

        CHECK(monitor.fault_latched == (monitor.latched_fault_mask != 0u));
        CHECK(monitor.fault == ((monitor.active_fault_mask != 0u) ||
                                (monitor.latched_fault_mask != 0u)));
        CHECK(!monitor.permit || !monitor.fault);
        CHECK((monitor.phase != AMS_AIR_PHASE_SHUTDOWN) || !monitor.permit);
        CHECK(ams_air_monitor_ready(&monitor) ==
              (monitor.feature_enabled &&
               monitor.configuration_valid &&
               monitor.command_valid &&
               monitor.feedback_valid &&
               monitor.boot_open_verified &&
               ((monitor.phase == AMS_AIR_PHASE_OFF) ||
                (monitor.phase == AMS_AIR_PHASE_PRECHARGE) ||
                (monitor.phase == AMS_AIR_PHASE_RUN)) &&
               monitor.transition_authorized &&
               (monitor.steady_state_valid || monitor.transition_pending) &&
               monitor.permit &&
               !monitor.fault &&
               !monitor.fault_latched &&
               (monitor.active_fault_mask == 0u) &&
               (monitor.latched_fault_mask == 0u)));
        CHECK(!monitor.precharge_complete ||
              (monitor.phase == AMS_AIR_PHASE_PRECHARGE));
        CHECK(!monitor.feedback_valid ||
              (monitor.pos_filter.debounced_valid &&
               monitor.neg_filter.debounced_valid &&
               monitor.precharge_filter.debounced_valid));
    }
}
