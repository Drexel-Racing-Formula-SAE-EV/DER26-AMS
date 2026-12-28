/**
 * @file can_log_health.c
 * @author Mahad Faisal* (current implementation, 2026)
 * @note First version by Cole Bardin (cab572@drexel.edu)
 * @brief messages about the AMS itself: weak cells, chip resets, reason for a limit, supplies, load,
 *        noise and crashes
 */

#include "app/can/can_frames_internal.h"
#include "app/diagnostics/ams_perf.h"
#include "app/tasks/error_task.h"
#include "drivers/can/ams_can_logger.h"
#include "shared/diag/chip_supply.h"
#include "drivers/current_stream.h"
#include "shared/diag/fpu_flags.h"
#include "shared/diag/interrupts_off.h"
#include "shared/diag/task_wait.h"
#include "shared/diag/timeline.h"
#include "logic/cells/ams_cell_info.h"
#include "logic/current/fault_snapshot.h"
#include "shared/log/run_stats.h"

#include <math.h>
#include <string.h>

#if !AMS_CHARGER_ONLY_BUILD
/* 0x6C1 goes out behind all other traffic. It is information only, so a frame
 * that finds no room is dropped and shows as a skipped sequence. */
void canbus_send_cell_info(canbus_device_t *canbus,
                           const app_data_t *data,
                           uint8_t sequence)
{
    ams_cell_info_t info;
    uint8_t payload[8];

    taskENTER_CRITICAL();
    info.weakest = data->weak_cell;
    info.reset_count = data->adbms_device_reset_count;
    info.chain_restart_count = data->adbms_chain_restart_count;
    info.reset_count_valid = (data->adbms_c_last_valid_tick != 0u);
    info.parallel_valid = data->parallel_connection_observer.advisory_valid;
    info.parallel_warning = data->parallel_connection_observer.suspect;
    memcpy(info.parallel_suspect_mask,
           data->parallel_connection_observer.suspect_mask,
           sizeof(info.parallel_suspect_mask));
    taskEXIT_CRITICAL();

    ams_cell_info_encode(&info, sequence, osKernelGetTickCount(), payload);
    (void)canbus_tx_aux(canbus, CAN_ID_LOG_CELL_INFO, payload);
}

/* 0x6C2, same rules. True when queued: an event is tried again until then. */
bool canbus_send_chip_reset(canbus_device_t *canbus,
                            const app_data_t *data,
                            uint8_t *sequence)
{
    ams_chip_reset_event_t event;
    uint8_t payload[8];

    taskENTER_CRITICAL();
    event = data->chip_recovery.event;
    taskEXIT_CRITICAL();
    ams_chip_reset_encode(&event, payload);
    if(!canbus_tx_aux(canbus, CAN_ID_LOG_CHIP_RESET, payload))
    {
        return false;
    }
    *sequence = event.sequence;
    return true;
}

#if AMS_VEHICLE_60S
/* Why the published limit is 0 A or lower than normal, and where. */
static void status_limit_reason(const ams_power_can_snapshot_t *power, uint32_t solver_reasons,
                                ams_status_reason_t *r)
{
    if((power->valid == 0u) ||
       ((r->flags & (AMS_STATUS_REASON_LIMIT_HELD | AMS_STATUS_REASON_LIMIT_BACKUP)) != 0u))
    {
        const uint32_t fatal = solver_reasons & ams_sop_fatal_reasons();
        r->limit_reason = AMS_LIMIT_REASON_FATAL_BIT;
        while((r->limit_reason < (AMS_LIMIT_REASON_FATAL_BIT + 31u)) &&
              ((fatal & (1uL << (r->limit_reason - AMS_LIMIT_REASON_FATAL_BIT))) == 0u))
        {
            r->limit_reason++;
        }
        return;
    }
    const uint8_t binding = power->discharge_binding[1];
    if((binding == AMS_SOP_BIND_NONE) || (binding == AMS_SOP_BIND_CURRENT_PATH) ||
       (binding == AMS_SOP_BIND_HORIZON_ENVELOPE) || (binding == AMS_SOP_BIND_MISSION_PROFILE))
    {
        return;
    }
    r->limit_reason = (uint8_t)(AMS_LIMIT_REASON_BINDING + binding);
    if((r->place == AMS_REASON_PLACE_NONE) &&
       (power->discharge_limiting_segment[1] < NSMBS))
    {
        r->place = AMS_REASON_PLACE_CHIP;
        r->segment = power->discharge_limiting_segment[1];
    }
}

/* 0x6C3, 0x6C5, 0x6C8, 0x6CA and 0x6CC with 0x6CD share 20 frames a second, so that the log stays within
 * the bus load of tools/check_can_load_budget.py: the last four wait for the others. */
static uint32_t shared_ms;
static bool shared_free(uint32_t now) { return (uint32_t)(now - shared_ms) >= AMS_SHARED_LOG_PERIOD_MS; }

/* 0x6C3, same rules as 0x6C1. A reason that came and went since the last frame is
 * still in it. */
void canbus_send_status_reason(canbus_device_t *canbus, app_data_t *data, uint32_t now)
{
    static ams_status_reason_t sent;
    static uint32_t sent_tick;
    static uint8_t sequence;
    ams_status_reason_t r = {0};
    ams_power_can_snapshot_t power;
    uint8_t payload[8];

    taskENTER_CRITICAL();
    power = data->power_can_snapshot;
    r.blockers = data->bms_blockers_seen | data->bms_supervisor_blockers;
    r.flags = (uint8_t)((data->bms_state ? AMS_STATUS_REASON_BMS_OK : 0u) |
        ((data->power_state.limit_held != 0u) ? AMS_STATUS_REASON_LIMIT_HELD : 0u) |
        ((data->power_state.backup_active != 0u) ? AMS_STATUS_REASON_LIMIT_BACKUP : 0u) |
        (AMS_TEST_RELAXED ? AMS_STATUS_REASON_RELAXED : 0u));
    if((r.blockers & AMS_BMS_BLOCK_VOLTAGE) != 0u)
    {
        const bool low = data->undervoltage_fault;
#if AMS_TEST_RELAXED
        const bool high = data->overvoltage_fault || data->voltage_fault_state.ov_logged;
#else
        const bool high = data->overvoltage_fault;
#endif
        r.detail = (uint8_t)(data->voltage_fault_latched ? data->voltage_fault_latched_reason :
                                                          data->voltage_fault_reason);
        if(low || high || data->voltage_fault_latched)
        {
            r.place = AMS_REASON_PLACE_CELL;
            r.segment = low ? data->min_voltage_seg : data->max_voltage_seg;
            r.index = low ? data->min_voltage_cell : data->max_voltage_cell;
        }
        else
        {
            r.place = AMS_REASON_PLACE_CHIP;
            for(uint8_t ic = 0u; ic < NSMBS; ic++)
            {
                if(data->acc.updated_voltage_mask[ic] != ((1u << NCELLS) - 1u))
                {
                    r.segment = ic;
                    break;
                }
            }
        }
    }
    else if((r.blockers & AMS_BMS_BLOCK_TEMP) != 0u)
    {
        r.detail = (uint8_t)(data->temp_fault_latched ? data->temp_fault_latched_reason :
                                                       data->temp_fault_reason);
        r.place = AMS_REASON_PLACE_SENSOR;
        r.segment = data->max_temp_seg;
        r.index = data->max_temp_sensor;
        for(uint8_t ic = 0u; (ic < NSMBS) && !data->overtemp_fault && !data->temp_fault_latched; ic++)
        {
            const uint32_t missing = ((1UL << NTEMPS) - 1UL) & (~data->acc.usable_temp_mask[ic] |
                data->acc.temp_open_mask[ic] | data->acc.temp_short_mask[ic]);
            if(missing != 0u)
            {
                r.segment = ic;
                r.index = (uint8_t)__builtin_ctz(missing);
                break;
            }
        }
    }
    else if((r.blockers & AMS_BMS_BLOCK_CURRENT) != 0u)
    {
        r.detail = (uint8_t)(data->current_fault_latched ? data->current_fault_latched_reason :
                                                          data->current_fault_reason);
    }
    taskEXIT_CRITICAL();

    status_limit_reason(&power, data->power_state.raw_result.reason_flags, &r);
    if(!data->bms_state && (r.limit_reason == 0u))
    {
        r.limit_reason = AMS_LIMIT_REASON_BMS_OFF;
    }
    if((memcmp(&r, &sent, sizeof(r)) == 0) &&
       ((uint32_t)(now - sent_tick) < AMS_STATUS_REASON_PERIOD_MS))
    {
        return;
    }
    ams_status_reason_encode(&r, sequence, payload);
    if(canbus_tx_aux(canbus, CAN_ID_LOG_BLOCKERS, payload))
    {
        shared_ms = now;
        sequence++;
        sent = r;
        sent_tick = now;
        taskENTER_CRITICAL();
        data->bms_blockers_seen = 0u;
        taskEXIT_CRITICAL();
    }
}

#if AMS_VEHICLE_60S
/* 0x6C6, same rules. Every 100 ms; one page goes out every 200 ms. */
void canbus_send_supply(canbus_device_t *canbus, const app_data_t *data, uint32_t now)
{
    static ams_supply_t chip[AMS_NOISE_CHIPS];
    static uint32_t seen[AMS_NOISE_CHIPS];
    static uint32_t sent;
    static uint8_t page;
    static uint8_t sequence;
    uint8_t payload[8];

    /* The values are not valid for a moment while the chip is being read. */
    taskENTER_CRITICAL();
    for(uint8_t ic = 0u; (ic < NSMBS) && (ic < AMS_NOISE_CHIPS); ic++)
    {
        const adbms6830_ic_diag_t *const d = &data->acc.smb.diag[ic];
        if(d->reference_values_valid)
        {
            chip[ic] = (ams_supply_t){ .valid = true, .supply_mv = d->va_mv,
                .digital_mv = d->vd_mv, .temp_deci_c = d->die_temp_deci_c };
            seen[ic] = now;
        }
        else if((uint32_t)(now - seen[ic]) > AMS_SUPPLY_OLD_MS)
        {
            chip[ic].valid = false;
        }
    }
    taskEXIT_CRITICAL();
    if((uint32_t)(now - sent) < AMS_SUPPLY_PAGE_PERIOD_MS) return;

    ams_supply_t cpu = {0};
    if(page >= AMS_NOISE_CHIPS)
    {
        const chip_supply_t own = chip_supply_get();
        cpu = (ams_supply_t){ .valid = own.valid, .supply_mv = (int16_t)own.supply_mv,
            .temp_deci_c = own.temp_deci_c,
            .dips = (uint8_t)((own.dips > 255u) ? 255u : own.dips),
            .reset_reason = (uint8_t)chip_reset_reason((uint8_t)(ams_safety_reset_flags() >> 24u)) };
    }
    ams_supply_encode((page < AMS_NOISE_CHIPS) ? &chip[page] : &cpu, page, sequence, payload);
#if AMS_CURRENT_STREAM
    /* The converter is busy since the start: so old are the voltage and temperature. */
    if((page >= AMS_NOISE_CHIPS) && current_stream_running()) payload[1] |= 2u;
#endif
    if(canbus_tx_aux(canbus, CAN_ID_LOG_SUPPLY, payload))
    {
        sent = now;
        page = (uint8_t)((page + 1u) % AMS_SUPPLY_PAGES);
        if(page == 0u) sequence++;
    }
}
#endif

/* 0x6CC and 0x6CD in turn, same rules. Both are from the same moment. They take their
 * place in the 20 shared frames a second, so the bus load stays the same. */
void canbus_send_race_energy(canbus_device_t *canbus, const app_data_t *data, uint32_t now)
{
    static ams_race_energy_t race;
    static uint32_t sent_ms, read_ms;
    static uint8_t sequence;
    static bool charge;
    uint8_t payload[8];
    if(((uint32_t)(now - sent_ms) < AMS_RACE_ENERGY_FRAME_MS) || !shared_free(now)) return;
    if(!charge)
    {
        taskENTER_CRITICAL();
        race = data->race_energy;
        taskEXIT_CRITICAL();
        read_ms = now;
    }
    ams_race_energy_encode(&race, charge, sequence, read_ms, payload);
    if(!canbus_tx_aux(canbus, charge ? CAN_ID_LOG_RACE_CHARGE : CAN_ID_LOG_RACE_ENERGY, payload)) return;
    if(charge) sequence++;
    charge = !charge;
    sent_ms = shared_ms = now;
}

/* Tools/logs/decode_can_log.py of the ECU has the same order, then idle and the
 * interrupts. */
#define AMS_TASK_IDLE 9u
#define AMS_TASK_INTERRUPTS 10u
#define AMS_TASK_NUMBERS 11u

static TaskHandle_t task_handle(const app_data_t *data, uint8_t number)
{
    const TaskHandle_t handle[AMS_TASK_IDLE] = {
        data->error_task, data->current_task, data->adbms_task, data->canbus_task, data->estimator_task,
        data->fan_task, data->imd_task, data->air_task, data->cli_task };
    return (number < AMS_TASK_IDLE) ? handle[number] : NULL;
}

static bool task_cycles(const app_data_t *data, uint8_t number, ams_perf_row_t *out)
{
    if(number == AMS_TASK_INTERRUPTS)
    {
        *out = (ams_perf_row_t){ .cycles = ams_perf_irq_cycles() };
        return true;
    }
    for(unsigned i = 0u; i < AMS_PERF_TASKS; i++)
    {
        if(ams_perf_get(i, out) && ((number == AMS_TASK_IDLE) ? (strcmp(out->name, "IDLE") == 0) :
                                    ((out->task != NULL) && (out->task == (const void *)task_handle(data, number)))))
        {
            return true;
        }
    }
    return false;
}

/* 0x6C8: one task every 100 ms, so each about once a second. 0x6C9: CAN errors, once a
 * second. Same rules. */
void canbus_send_run_stats(canbus_device_t *canbus, const app_data_t *data, uint32_t now)
{
    static uint64_t cycles[AMS_TASK_NUMBERS];
    static uint32_t read_ms[AMS_TASK_NUMBERS];
    static uint32_t task_ms, errors_ms;
    static uint8_t number, sequence;
    static can_errors_t errors, sent;
    uint8_t payload[8];

    /* The last error since the last call of this 100 Hz task: the interrupt for each
     * single error stays off. 7: none, only software writes it. */
    CAN_TypeDef *const can = canbus->hcan->Instance;
    const uint32_t esr = can->ESR;
    can_errors_note(&errors, (esr & CAN_ESR_LEC) >> CAN_ESR_LEC_Pos);
    can->ESR = CAN_ESR_LEC;
    if((uint32_t)(now - errors_ms) >= AMS_CAN_ERRORS_PERIOD_MS)
    {
        can_errors_encode(&errors, &sent, (uint8_t)((esr & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos),
                          (uint8_t)((esr & CAN_ESR_REC) >> CAN_ESR_REC_Pos), sequence, payload);
        if(canbus_tx_aux(canbus, CAN_ID_LOG_CAN_ERRORS, payload))
        {
            sequence++;
            sent = errors;
            errors_ms = now;
        }
        return;
    }

    ams_perf_row_t row;
    if(((uint32_t)(now - task_ms) < AMS_TASK_PERIOD_MS) || !shared_free(now)) return;
    if(!task_cycles(data, number, &row))
    {
        number = (uint8_t)((number + 1u) % AMS_TASK_NUMBERS);   /* not in this build */
        return;
    }
    const uint32_t cycles_per_ms = SystemCoreClock / 1000u;
    const uint64_t window = (uint64_t)(now - read_ms[number]) * cycles_per_ms;
    const uint64_t load = (window != 0u) ? (((row.cycles - cycles[number]) * 1000u) / window) : 0u;
    const uint32_t longest = row.max_slice_cycles / (cycles_per_ms / 100u);
    const run_task_t t = {
        .task = number,
        .fpu = fpu_flags_take(row.task),
        .cpu_permille = (uint16_t)((load > 1000u) ? 1000u : load),
        .longest_10us = (uint16_t)((longest > UINT16_MAX) ? UINT16_MAX : longest),
        .stack_free = (row.task != NULL) ?
            (uint16_t)uxTaskGetStackHighWaterMark((TaskHandle_t)(uintptr_t)row.task) : 0u };
    run_stats_task_encode(&t, payload);
    if(canbus_tx_aux(canbus, CAN_ID_LOG_TASK, payload))
    {
        cycles[number] = row.cycles;
        read_ms[number] = now;
        task_ms = shared_ms = now;
        number = (uint8_t)((number + 1u) % AMS_TASK_NUMBERS);
    }
}

enum { CELL_CHIP_LOCK, CURRENT_WINDOW_LOCK, LOCKS };
enum { CAN_RECEIVE, CAN_SEND_LOG, CLI_LINES, CLI_OUTPUT, QUEUES };
#define RTOS_PAGES (AMS_TASK_IDLE + 1u + LOCKS + QUEUES + AMS_BENCH_INTERRUPTS_OFF)

static uint32_t in_10us(uint32_t cycles) { return cycles / (SystemCoreClock / 100000u); }

static uint32_t task_number(const app_data_t *data, TaskHandle_t task)
{
    for(uint8_t i = 0u; (task != NULL) && (i < AMS_TASK_IDLE); i++)
    {
        if(task_handle(data, i) == task) return i;
    }
    return RTOS_NOBODY;
}

/* False: not in this build. */
static bool rtos_page(const canbus_device_t *canbus, const app_data_t *data, uint8_t page, uint32_t now,
                      uint8_t payload[8])
{
    static timeline_irq_t last;
    static uint32_t last_ms;
    if(page < AMS_TASK_IDLE)
    {
        task_wait_t w;
        if(!task_wait_get(task_handle(data, page), &w)) return false;
        rtos_page_encode(RTOS_TASK, page, w.late, w.skipped, in_10us(w.longest_job), payload);
        return true;
    }
    page -= AMS_TASK_IDLE;
    if(page == 0u)
    {
        const timeline_irq_t irq = timeline_irq_time();
        const uint32_t ms = (now != last_ms) ? (now - last_ms) : 1u;
        rtos_page_encode(RTOS_INTERRUPTS, 0u,
                         (uint32_t)(((uint64_t)(uint32_t)(irq.cycles - last.cycles) * 1000u) /
                                    ((uint64_t)ms * (SystemCoreClock / 1000u))),
                         in_10us(irq.longest), ((irq.count - last.count) * 1000u) / ms, payload);
        last = irq;
        last_ms = now;
        return true;
    }
    page -= 1u;
    if(page < LOCKS)
    {
        const lock_wait_t w = lock_wait_read((page == (uint8_t)CELL_CHIP_LOCK) ? &data->adbms_spi_wait :
                                                                                 &data->current_window_wait);
        rtos_page_encode(RTOS_LOCK, page, in_10us(w.longest),
                         rtos_pair(task_number(data, w.waited), task_number(data, w.held)),
                         rtos_pair(w.waits, w.timeouts), payload);
        return true;
    }
    page -= LOCKS;
    if(page < QUEUES)
    {
        const cli_device_t *const cli = &data->board.cli;
        const rtos_queue_t q =
            (page == (uint8_t)CAN_RECEIVE) ? (rtos_queue_t){canbus->rx_queue_high_water,
                                                            CANBUS_RX_QUEUE_DEPTH - 1u, canbus->rx_queue_drop_count} :
            (page == (uint8_t)CAN_SEND_LOG) ? (rtos_queue_t){canbus->tx_aux_most,
                                                             AMS_CAN_TX_AUX_DEPTH - 1u, canbus->tx_aux_full_count} :
            (page == (uint8_t)CLI_LINES) ? (rtos_queue_t){cli->rx_most, CLI_RX_QUEUE_DEPTH, cli->rx_queue_overflow} :
                                           (rtos_queue_t){cli->tx_high_water, CLI_TX_QUEUE_BYTES, cli->tx_dropped};
        rtos_page_encode(RTOS_QUEUE, page, q.most, q.size, q.lost, payload);
        return true;
    }
    if(AMS_BENCH_INTERRUPTS_OFF)
    {
        uint32_t where;
        const uint32_t longest = interrupts_off_longest(&where);
        rtos_page_encode(RTOS_INTERRUPTS_OFF, 0u, longest / (SystemCoreClock / 1000000u),
                         where >> 16u, where & 0xFFFFu, payload);
        return true;
    }
    else
    {
        return false;
    }
}

/* 0x6CA, same rules: late cycles, interrupts, mutexes and queues. */
void canbus_send_rtos(canbus_device_t *canbus, const app_data_t *data, uint32_t now)
{
    static uint32_t sent_ms;
    static uint8_t page, payload[8];
    static bool waits;          /* made, but the queue was full */
    if(((uint32_t)(now - sent_ms) < AMS_RTOS_PAGE_PERIOD_MS) || !shared_free(now)) return;
    for(uint8_t i = 0u; !waits && (i < RTOS_PAGES); i++)
    {
        waits = rtos_page(canbus, data, page, now, payload);
        page = (uint8_t)((page + 1u) % RTOS_PAGES);
    }
    if(waits && canbus_tx_aux(canbus, CAN_ID_LOG_WAITS, payload))
    {
        waits = false;
        sent_ms = shared_ms = now;
    }
}

#if AMS_CURRENT_STREAM
/* 0x6C7, same rules: the four parts of every new spectrum, one per call. */
void canbus_send_spectrum(canbus_device_t *canbus, const app_data_t *data)
{
    static noise_spectrum_t s;
    static uint32_t runs;
    static uint8_t part = NOISE_FRAMES;
    uint8_t payload[8];
    if(part >= NOISE_FRAMES)
    {
        taskENTER_CRITICAL();
        const bool is_new = data->spectrum_runs != runs;
        if(is_new) s = data->spectrum;
        runs = data->spectrum_runs;
        taskEXIT_CRITICAL();
        if(!is_new) return;
        part = 0u;
    }
    const uint32_t starts = data->board.current_sensor.stream_starts;
    noise_spectrum_encode(&s, part, (uint8_t)runs, (uint8_t)((starts > 255u) ? 255u : starts), payload);
    if(canbus_tx_aux(canbus, CAN_ID_LOG_NOISE_SPECTRUM, payload)) part++;
}

/* 0x6CB, same rules: one frame for every 20 ms since the last call. */
void canbus_send_snapshot(canbus_device_t *canbus, uint32_t now)
{
    static uint32_t due;
    uint8_t payload[8];
    if((uint32_t)(now - due) > (FAULT_SNAPSHOT_CATCH_UP * FAULT_SNAPSHOT_FRAME_MS))
    {
        due = now - (FAULT_SNAPSHOT_CATCH_UP * FAULT_SNAPSHOT_FRAME_MS);
    }
    for(; (uint32_t)(now - due) >= FAULT_SNAPSHOT_FRAME_MS; due += FAULT_SNAPSHOT_FRAME_MS)
    {
        if(!fault_snapshot_frame(payload) || !canbus_tx_aux(canbus, CAN_ID_LOG_FAULT_SNAPSHOT, payload)) return;
        fault_snapshot_sent();
    }
}
#endif

/* 0x6C4, same rules. Each frame covers the time since the last one sent. */
void canbus_send_noise(canbus_device_t *canbus, const app_data_t *data)
{
    static ams_noise_count_t last;
    static uint8_t sequence;
    ams_noise_count_t count = {0};
    uint8_t payload[8];

    taskENTER_CRITICAL();
    for(uint8_t ic = 0u; (ic < NSMBS) && (ic < AMS_NOISE_CHIPS); ic++)
    {
        count.bad_reply[ic] = data->acc.smb.health.pec_fail_count[ic];
    }
    count.spi_error = data->acc.smb.health.spi_error_count;
    count.rejected_current = data->board.current_sensor.rejected_sample_count;
    count.bus_off = data->can_busoff_count;
    count.reg_changed = data->reg_changed;
    count.brownout_code = data->brownout_code;
    taskEXIT_CRITICAL();

    ams_noise_encode(&count, &last, sequence, payload);
    if(canbus_tx_aux(canbus, CAN_ID_LOG_NOISE, payload))
    {
        sequence++;
        last = count;
    }
}

/* 0x6C5: the last crash, one frame per call and three times after every start.
 * now counts from the start of the CAN task. */
void canbus_send_crash(canbus_device_t *canbus, uint32_t now, uint32_t tick)
{
    static uint8_t copy;
    static uint8_t part;
    const crash_record_t *const crash = ams_safety_last_crash();
    uint8_t payload[8];
    if((crash == NULL) || (copy >= AMS_CRASH_COPIES) ||
       (now < (((copy + 1u) * AMS_CRASH_COPY_PERIOD_MS) + (part * AMS_CRASH_FRAME_PERIOD_MS))))
    {
        return;
    }
    /* The calls first: the record completes the message. */
    const crash_calls_t *const calls = ams_safety_last_calls();
    const uint8_t before = (calls != NULL) ? CRASH_CALLS_PARTS : 0u;
    if(part < before) crash_calls_encode(calls, part, copy, payload);
    else crash_frame_encode(crash, (uint8_t)(part - before), copy, payload);
    if(!canbus_tx_aux(canbus, CAN_ID_LOG_CRASH, payload)) return;
    shared_ms = tick;
    if(++part >= (before + CRASH_FRAME_PARTS))
    {
        part = 0u;
        copy++;
    }
}
#endif
#endif
