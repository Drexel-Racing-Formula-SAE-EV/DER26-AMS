/* values_table.c - see values_table.h. Author: Mahad Faisal* (2026) */
#include "app/values_table.h"

#include <string.h>

#include "app/diagnostics/ams_event_log.h"
#include "logic/faults/ams_safety.h"
#include "shared/can/ams_ecu_messages.h"
#include "shared/diag/chip_supply.h"

extern app_data_t app;

/* ---- Bench only, DER_BENCH_HOLDS. ---- */
static const der_hold_t holds[AMS_HOLDS] = {
    [AMS_HOLD_FAN] = { "fan", "%", 0.0f, 100.0f },     /* fan_task.c: not when the cells are too hot */
};
static der_held_t held[AMS_HOLDS];

/* BMS_OK is low and the relays are open. */
static bool may_hold(void) { return !app.bms_state && !app.air_state; }

/* ---- Values that are not one variable. ---- */
enum { COMMIT, UPTIME, STATE, LIMIT_BY, SUPPLY, CHIP_TEMP, CAN_TX_ERRORS, CAN_RX_ERRORS, CAN_WAITING, ANSWERED, DROPPED, STARTS, HELD, MESSAGE_LIST };

static uint32_t waiting(const canbus_device_t *canbus)
{
    const ams_can_tx_scheduler_t *const s = &canbus->tx_scheduler;
    return (uint32_t)(s->aux_head + AMS_CAN_TX_AUX_DEPTH - s->aux_tail) % AMS_CAN_TX_AUX_DEPTH;
}

static uint32_t commit(void)        /* the first 8 characters */
{
    const char *const text = AMS_BUILD_GIT_COMMIT;
    uint32_t out = 0u;
    for(uint32_t i = 0u; (i < 8u) && (text[i] != '\0'); i++)
    {
        const char c = text[i];
        const uint32_t digit = ((c >= '0') && (c <= '9')) ? (uint32_t)(c - '0') :
                               ((c >= 'a') && (c <= 'f')) ? (uint32_t)(c - 'a') + 10u : 16u;
        if(digit > 15u) return 0u;  /* not a commit */
        out = (out << 4) | digit;
    }
    return out;
}

static uint32_t special(uint8_t which)
{
    switch(which)
    {
        case COMMIT: return commit();
        case UPTIME: return osKernelGetTickCount();
        case STATE: return (uint32_t)app.state;
        case LIMIT_BY: return app.power_can_snapshot.discharge_binding[1];
        case SUPPLY: return chip_supply_get().supply_mv;
        case CHIP_TEMP: return (uint32_t)(int32_t)chip_supply_get().temp_deci_c;
        case CAN_TX_ERRORS: return (app.board.canbus.hcan->Instance->ESR & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos;
        case CAN_RX_ERRORS: return (app.board.canbus.hcan->Instance->ESR & CAN_ESR_REC) >> CAN_ESR_REC_Pos;
        case CAN_WAITING: return waiting(&app.board.canbus);
        case ANSWERED: return ams_values.answered;
        case DROPPED: return ams_values.dropped;
        case STARTS: return ams_fault_log_get()->boot_sequence;
        case HELD: return held[AMS_HOLD_FAN].on ? 1u : 0u;
        case MESSAGE_LIST: return CAN_MESSAGES_HASH;
        default: return 0u;
    }
}

/* Counted from 1, as on the pack: segment 1 to 4, cell 1 to 15. */
static uint32_t place(uint8_t which)
{
    const uint8_t *const at[] = { &app.min_voltage_seg, &app.min_voltage_cell, &app.max_voltage_seg,
                                  &app.max_voltage_cell, &app.max_temp_seg, &app.max_temp_sensor };
    return *at[which] + 1u;
}

/* FreeRTOS counts in words. */
#define STACK(n, id)  DER_VALUE("stack_" n, "B", 4.0f, app.rtos_stack_high_water_words[id])
#define REPLIES(n, i) DER_VALUE("bad_replies_s" n, "", 1.0f, app.acc.smb.health.pec_fail_count[i])

static const der_value_t table[] = {
    DER_CALL("commit", "hex", 1.0f, DER_U32, special, COMMIT),
    DER_CALL("uptime", "s", 0.001f, DER_U32, special, UPTIME),
    DER_CALL("starts", "", 1.0f, DER_U32, special, STARTS),
    DER_CALL("held", "", 1.0f, DER_U8, special, HELD),              /* bit n: held value n, bench only */
    DER_CALL("message_list", "hex", 1.0f, DER_U32, special, MESSAGE_LIST),
    DER_CALL("state", "", 1.0f, DER_U8, special, STATE),            /* state_t: 3 is driving */
    DER_VALUE("bms_ok", "", 1.0f, app.bms_state),
    DER_VALUE("bms_ok_blockers", "hex", 1.0f, app.bms_supervisor_blockers),     /* AMS_BMS_BLOCK_TABLE */

    DER_VALUE("fault_hard", "", 1.0f, app.hard_fault),
    DER_VALUE("fault_soft", "", 1.0f, app.soft_fault),
    DER_VALUE("fault_voltage", "", 1.0f, app.voltage_fault),
    DER_VALUE("fault_temp", "", 1.0f, app.temp_fault),
    DER_VALUE("fault_current", "", 1.0f, app.current_fault),
    DER_VALUE("fault_chips", "", 1.0f, app.adbms_diag_fault),
    DER_VALUE("fault_can", "", 1.0f, app.canbus_fault),
    DER_VALUE("fault_fuse", "", 1.0f, app.fuse_fault),
    DER_VALUE("fault_imd", "", 1.0f, app.imd_fault),
    DER_VALUE("fault_task_late", "", 1.0f, app.task_heartbeat_fault),

    DER_VALUE("pack_voltage", "V", 1.0f, app.total_voltage),
    DER_VALUE("cell_min", "V", 1.0f, app.min_voltage),
    DER_CALL("cell_min_segment", "", 1.0f, DER_U8, place, 0u),
    DER_CALL("cell_min_number", "", 1.0f, DER_U8, place, 1u),
    DER_VALUE("cell_max", "V", 1.0f, app.max_voltage),
    DER_CALL("cell_max_segment", "", 1.0f, DER_U8, place, 2u),
    DER_CALL("cell_max_number", "", 1.0f, DER_U8, place, 3u),
    DER_VALUE("cells_valid", "", 1.0f, app.voltage_valid),
    DER_VALUE("temp_max", "C", 1.0f, app.max_temp),
    DER_CALL("temp_max_segment", "", 1.0f, DER_U8, place, 4u),
    DER_CALL("temp_max_number", "", 1.0f, DER_U8, place, 5u),
    DER_VALUE("temp_average", "C", 1.0f, app.avg_temp),
    DER_VALUE("temps_valid", "", 1.0f, app.temp_valid),

    DER_VALUE("current", "A", 1.0f, app.current),
    DER_VALUE("current_valid", "", 1.0f, app.current_valid),
    DER_VALUE("current_50a", "A", 1.0f, app.board.current_sensor.current_50a),
    DER_VALUE("current_800a", "A", 1.0f, app.board.current_sensor.current_800a),
    DER_VALUE("zero_50a", "A", 1.0f, app.board.current_sensor.zero_offset_50a),
    DER_VALUE("zero_800a", "A", 1.0f, app.board.current_sensor.zero_offset_800a),

    DER_VALUE("limit_discharge", "A", 1.0f, app.power_can_snapshot.discharge_current_a[1]),
    DER_VALUE("limit_charge", "A", 1.0f, app.power_can_snapshot.charge_current_a[1]),
    DER_CALL("limit_set_by", "", 1.0f, DER_U8, special, LIMIT_BY),  /* ams_sop_binding_t */
    DER_VALUE("limit_valid", "", 1.0f, app.power_can_snapshot.valid),
    DER_VALUE("limit_held", "", 1.0f, app.power_state.limit_held),
    DER_VALUE("limit_backup", "", 1.0f, app.power_state.backup_active),

    REPLIES("1", 0), REPLIES("2", 1), REPLIES("3", 2), REPLIES("4", 3),
    DER_VALUE("chip_resets", "", 1.0f, app.adbms_device_reset_count),
    DER_VALUE("chip_resets_last", "hex", 1.0f, app.adbms_last_device_reset_mask),   /* one bit per chip */
    DER_VALUE("chain_restarts", "", 1.0f, app.adbms_chain_restart_count),
    DER_VALUE("scan_time", "ms", 1.0f, app.adbms_last_scan_duration_ms),
    DER_VALUE("scan_time_max", "ms", 1.0f, app.adbms_max_scan_duration_ms),

    DER_VALUE("can_errors", "", 1.0f, app.can_error_count),
    DER_VALUE("can_bus_offs", "", 1.0f, app.can_busoff_count),
    DER_VALUE("can_restarts", "", 1.0f, app.can_recover_count),
    DER_CALL("can_send_errors", "", 1.0f, DER_U8, special, CAN_TX_ERRORS),
    DER_CALL("can_recv_errors", "", 1.0f, DER_U8, special, CAN_RX_ERRORS),
    DER_CALL("can_waiting", "", 1.0f, DER_U8, special, CAN_WAITING),
    DER_VALUE("can_waiting_max", "", 1.0f, app.board.canbus.tx_aux_most),
    DER_VALUE("can_task_max", "ms", 1.0f, app.can_task_max_duration_ms),
    DER_CALL("live_answered", "", 1.0f, DER_U32, special, ANSWERED),
    DER_CALL("live_dropped", "", 1.0f, DER_U32, special, DROPPED),

    STACK("error", AMS_RTOS_TASK_ERROR), STACK("current", AMS_RTOS_TASK_CURRENT),
    STACK("cells", AMS_RTOS_TASK_ADBMS), STACK("can", AMS_RTOS_TASK_CAN),
    STACK("estimator", AMS_RTOS_TASK_ESTIMATOR), STACK("fan", AMS_RTOS_TASK_FAN),
    STACK("air", AMS_RTOS_TASK_AIR), STACK("imd", AMS_RTOS_TASK_IMD), STACK("cli", AMS_RTOS_TASK_CLI),
    DER_VALUE("free_ram_min", "B", 1.0f, app.rtos_heap_min_ever_free_bytes),
    DER_CALL("board_supply", "V", 0.001f, DER_U16, special, SUPPLY),
    DER_CALL("board_temp", "C", 0.1f, DER_I16, special, CHIP_TEMP),
};
_Static_assert(NSMBS >= 4, "bad_replies has four chips");

/* ---- Lists ---- */
static const char *build_text(uint32_t number) { return (number != 0u) ? NULL : DER_BENCH_HOLDS ? AMS_BUILD_PROFILE_NAME "-holds" : AMS_BUILD_PROFILE_NAME; }

static bool event_word(uint32_t number, uint8_t word, uint32_t *out)
{
    der_event_t e;
    if(!ams_event_log_read(number, &e)) return false;
    *out = der_event_word(&e, word);
    return true;
}

static void crash_range(uint32_t *first, uint32_t *next)
{
    const crash_record_t *const r = ams_safety_last_crash();
    *first = (r != NULL) ? r->sequence : 0u;
    *next = (r != NULL) ? (r->sequence + 1u) : 0u;
}

#define CRASH_WORDS (sizeof(crash_record_t) / 4u)
static bool crash_word(uint32_t number, uint8_t word, uint32_t *out)
{
    const crash_record_t *const r = ams_safety_last_crash();
    const crash_calls_t *const calls = ams_safety_last_calls();
    if((r == NULL) || (number != r->sequence)) return false;
    *out = 0u;      /* no calls known */
    if(word < CRASH_WORDS) memcpy(out, (const uint8_t *)r + (4u * word), 4u);
    else if(calls != NULL) memcpy(out, (const uint8_t *)calls + (4u * (word - CRASH_WORDS)), 4u);
    return true;
}

static bool hold_word(uint32_t number, uint8_t word, uint32_t *out)
{
    return DER_BENCH_HOLDS && der_hold_word(holds, AMS_HOLDS, number, word, out);
}
static void hold_range(uint32_t *first, uint32_t *next)
{
    *first = 0u;
    *next = DER_BENCH_HOLDS ? AMS_HOLDS : 0u;
}

static const der_list_t lists[DER_LISTS] = {
    [DER_LIST_BUILD] = DER_TEXT_LIST(8u, 1u, build_text),
    [DER_LIST_EVENTS] = { .words = DER_EVENT_WORDS, .range = ams_event_log_range, .read = event_word },
    [DER_LIST_EVENT_NAMES] = DER_TEXT_LIST(6u, AMS_EVENT_COUNT, ams_event_name),
    [DER_LIST_CRASH] = { .words = 2u * CRASH_WORDS, .range = crash_range, .read = crash_word },
    [DER_LIST_HOLDS] = { .words = DER_HOLD_WORDS, .range = hold_range, .read = hold_word },
};

der_values_t ams_values = {
    .table = table, .count = sizeof(table) / sizeof(table[0]), .lists = lists,
    .holds = holds, .held = held, .hold_count = AMS_HOLDS, .may_hold = may_hold,
};

void ams_values_answer(canbus_device_t *canbus, uint32_t now)
{
    CAN_HandleTypeDef *const can = canbus->hcan;
    /* Full: at least one more came and is gone. No interrupt for it, so no CAN error. */
    if((can->Instance->RF1R & CAN_RF1R_FOVR1) != 0u)
    {
        can->Instance->RF1R = CAN_RF1R_FOVR1;
        ams_values.dropped++;
    }
    for(uint32_t i = 0u; (i < 3u) && (HAL_CAN_GetRxFifoFillLevel(can, CAN_RX_FIFO1) != 0u); i++)
    {
        CAN_RxHeaderTypeDef header;
        uint8_t request[8] = {0}, reply[8];
        if(HAL_CAN_GetRxMessage(can, CAN_RX_FIFO1, &header, request) != HAL_OK) return;
        if((header.IDE != CAN_ID_STD) || (header.StdId != DER_ID_TO_AMS) || (header.RTR != CAN_RTR_DATA)) continue;
        if(waiting(canbus) >= (AMS_CAN_TX_AUX_DEPTH / 2u))
        {
            ams_values.dropped++;
            continue;
        }
        if(der_values_answer(&ams_values, now, request, (uint8_t)header.DLC, reply))
        {
            (void)canbus_tx_aux(canbus, DER_ID_FROM_AMS, reply);
        }
    }
}
