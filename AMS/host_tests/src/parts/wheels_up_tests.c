/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: wheels-up build.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

#if defined(AMS_HOST_WHEELS_UP_SIL)
#if defined(DER26_STM32_SIL)
#include "mailbox.h"
_Static_assert(!AMS_PROFILE_BMS_RUNTIME_AUTHORITY_ALLOWED, "SIL requires an inhibited profile");
_Static_assert(!AMS_PROFILE_BALANCE_RUNTIME_AUTHORITY_ALLOWED, "SIL requires inhibited balancing");
#endif
/* The simulated supervisor output feeds the real CAN
 * encoder through the emulated HAL mailbox; it never controls GPIO hardware. */
static void run_wheels_up_sil(void)
{
    static CAN_HandleTypeDef hcan;
    static CAN_TypeDef registers;
    test_60s_hall_polarity();
    init_fake_app();
    hcan.Instance = &registers;
    registers.TSR = CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2;
    registers.IER = CAN_IT_TX_MAILBOX_EMPTY;
    app.board.canbus.started = true;
    app.board.canbus.notification_active = true;
    app.board.canbus.hcan = &hcan;
    sil_attach_current_adcs(&app);
    app.state = STATE_DISCARGE;
    app.bms_output_inhibit = false;
    app.voltage_valid = true;
    app.voltage_usable_cell_count = AMS_PACK_SERIES_CELLS;
    app.temp_valid = app.temp_authority_valid = true;
    app.temp_fault = app.temp_read_fault = app.temp_fan_max = false;
    app.adbms_balance_durable_zero_verified = true;
    tx_free_level = 3u;
#if defined(DER26_STM32_SIL)
    sil_mailbox.frame_count = 0u;
#endif
    const can_measurement_view_t pack = {
        .voltage_valid = true, .temperature_valid = true, .current_valid = true,
        .pack_voltage_V = 219.9f, .current_A = 7.0f,
        .min_cell_mv = 3656u, .max_cell_mv = 3668u,
        .min_temp_deci_c = 204, .avg_temp_deci_c = 210, .max_temp_deci_c = 219,
        .usable_cell_count = AMS_PACK_SERIES_CELLS,
        .usable_temp_count = NSMBS * NTEMPS,
    };
    ams_power_can_snapshot_t *limits = &app.power_can_snapshot;
    limits->valid = limits->authority_valid = 1u;
    limits->reason_flags = AMS_SOP_REASON_REGEN_INHIBITED;
    limits->discharge_power_w_1s = 2200.0f;
    for(unsigned i = 0; i < 4u; ++i)
        limits->discharge_current_a[i] = 10.0f;

    for(uint8_t seq = 1; seq <= 4u; ++seq)
    {
        fake_tick = 100u * seq;
        app.temp_authority_oldest_tick = fake_tick;
        sil_run_current_sample(&app, -7.0f);
        CHECK(app.current_valid && fabsf(app.current - 7.0f) < 0.3f);
        app.imd_ok = seq != 4u;
        app.imd_fault = !app.imd_ok;
        app.hard_fault = app.imd_fault;
        app.bms_state = error_task_bms_ready(&app, fake_tick);
        CHECK(app.bms_state == (seq != 4u));
#if defined(DER26_STM32_SIL)
        if (app.bms_state)
            sil_mailbox.authority_mask |= 1u << (seq - 1u);
#endif
        limits->generation = seq;
        limits->authority_valid = app.bms_state;
        limits->measurement_timestamp_ms = fake_tick;
        limits->solve_timestamp_ms = fake_tick;
        tx_count = 0u;
        canbus_device_t *dev = &app.board.canbus;
        CHECK(canbus_publish_protected_generation(dev, &app, &pack, seq, fake_tick) == HAL_OK);
        /* Simulate one arbitration winner at a time. Refill only through IRQ. */
        while(tx_count < 11u)
        {
            unsigned winner = 3u;
            uint32_t lowest = UINT32_MAX;
            for(unsigned i = 0u; i < 3u; ++i)
            {
                uint32_t tir = registers.sTxMailBox[i].TIR;
                if((tir & CAN_TI0R_TXRQ) && tir < lowest)
                {
                    lowest = tir;
                    winner = i;
                }
            }
            CHECK(winner < 3u);
            CAN_TxMailBox_TypeDef *mb = &registers.sTxMailBox[winner];
            tx_log[tx_count].stdid = mb->TIR >> CAN_TI0R_STID_Pos;
            tx_log[tx_count].ide = mb->TIR & CAN_ID_EXT;
            tx_log[tx_count].dlc = mb->TDTR & 15u;
            for(unsigned j = 0u; j < 8u; ++j)
                tx_log[tx_count].data[j] = (uint8_t)((j < 4u ? mb->TDLR : mb->TDHR) >> (8u * (j % 4u)));
            tx_count++;
            mb->TIR &= ~CAN_TI0R_TXRQ;
            registers.TSR |= (CAN_TSR_TME0 << winner) |
                             ((CAN_TSR_RQCP0 | CAN_TSR_TXOK0) << (8u * winner));
            canbus_irq_handler(&hcan);
            CHECK(dev->tx_scheduler.protected_required_complete_count ==
                  (uint32_t)(seq - 1u) + (tx_count >= 8u));
        }
        CHECK(!dev->tx_scheduler.protected_active.valid);
        canbus_update_authority_from_wire_completion(&app, dev);
        CHECK(app.can_authority_ready);
        for(uint32_t i = 0u; i < tx_count; ++i)
        {
#if defined(DER26_STM32_SIL)
            uint32_t index = sil_mailbox.frame_count;
            assert(index < SIL_FRAME_CAPACITY && tx_log[i].ide == CAN_ID_STD && tx_log[i].dlc == 8u);
            sil_can_frame_t frame = { .tick_ms = fake_tick, .id = tx_log[i].stdid };
            memcpy(frame.data, tx_log[i].data, sizeof(frame.data));
            sil_mailbox.frames[index] = frame;
            sil_mailbox.frame_count = index + 1u;
#else
            printf("%lu %03lX", (unsigned long)fake_tick,
                   (unsigned long)tx_log[i].stdid);
            for(unsigned j = 0; j < 8u; ++j)
                printf(" %02X", (unsigned)tx_log[i].data[j]);
            putchar('\n');
#endif
        }
    }
    fake_tick += AMS_CAN_ECU_HEARTBEAT_TIMEOUT_MS;
    canbus_update_authority_from_wire_completion(&app, &app.board.canbus);
    CHECK(app.can_authority_ready && !app.can_authority_refresh_pending);
    fake_tick++;
    canbus_update_authority_from_wire_completion(&app, &app.board.canbus);
    CHECK(!app.can_authority_ready && app.board.canbus.tx_authority_expiry_count == 1u);
    CHECK(app.can_authority_refresh_pending);
    canbus_update_authority_from_wire_completion(&app, &app.board.canbus);
    CHECK(app.can_authority_refresh_pending && app.board.canbus.tx_authority_expiry_count == 1u);
}
#endif
