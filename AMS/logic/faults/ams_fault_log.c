/**
 * @file ams_fault_log.c
 * @brief The retained fault log: CRC, recovery, init, events, snapshot, clear and event names.
 */

#include "logic/faults/ams_safety_internal.h"

#include <string.h>

ams_fault_log_t g_fault_log AMS_NOINIT;

static void ams_safety_memory_barrier(void)
{
#if AMS_HOST_TEST
    __asm__ volatile("" ::: "memory");
#else
    __DMB();
#endif
}

static uint32_t ams_fault_log_crc32_byte(uint32_t crc, uint8_t value)
{
    crc ^= value;
    for(uint32_t bit = 0u; bit < 8u; bit++)
    {
        uint32_t mask = 0u - (crc & 1u);
        crc = (crc >> 1u) ^ (0xEDB88320u & mask);
    }
    return crc;
}

static uint32_t ams_fault_log_crc32_u16(uint32_t crc, uint16_t value)
{
    crc = ams_fault_log_crc32_byte(crc, (uint8_t)(value & 0xFFu));
    return ams_fault_log_crc32_byte(crc, (uint8_t)(value >> 8u));
}

static uint32_t ams_fault_log_crc32_u32(uint32_t crc, uint32_t value)
{
    for(uint32_t shift = 0u; shift < 32u; shift += 8u)
    {
        crc = ams_fault_log_crc32_byte(crc,
                                       (uint8_t)((value >> shift) & 0xFFu));
    }
    return crc;
}

static uint32_t ams_fault_log_entry_crc(const ams_fault_log_entry_t *entry)
{
    uint32_t crc = UINT32_MAX;

    crc = ams_fault_log_crc32_u32(crc, entry->boot_sequence);
    crc = ams_fault_log_crc32_u32(crc, entry->sequence);
    crc = ams_fault_log_crc32_u32(crc, entry->tick);
    crc = ams_fault_log_crc32_u16(crc, entry->event);
    crc = ams_fault_log_crc32_u16(crc, entry->reason);
    crc = ams_fault_log_crc32_u32(crc, entry->arg0);
    crc = ams_fault_log_crc32_u32(crc, entry->arg1);
    return ~crc;
}

static bool ams_fault_log_entry_valid(const ams_fault_log_entry_t *entry)
{
    return (entry != NULL) &&
           (entry->commit == AMS_FAULT_LOG_ENTRY_COMMIT) &&
           (entry->sequence != 0u) &&
           (entry->event >= (uint16_t)AMS_FAULT_LOG_BOOT) &&
           (entry->event < (uint16_t)AMS_FAULT_LOG_EVENT_COUNT) &&
           (entry->crc32 == ams_fault_log_entry_crc(entry));
}

static bool ams_fault_log_sequence_after(uint32_t lhs, uint32_t rhs)
{
    uint32_t distance = lhs - rhs;
    return (distance != 0u) && (distance < 0x80000000u);
}

static uint32_t ams_fault_log_next_sequence(uint32_t sequence)
{
    sequence++;
    return (sequence == 0u) ? 1u : sequence;
}

static bool ams_fault_log_schema_valid(void)
{
    return (g_fault_log.magic == AMS_FAULT_LOG_MAGIC) &&
           (g_fault_log.version == AMS_FAULT_LOG_VERSION) &&
           (g_fault_log.entry_size == (uint16_t)sizeof(ams_fault_log_entry_t));
}

static void ams_fault_log_reset_raw(void)
{
    ams_safety_zero_bytes(&g_fault_log, sizeof(g_fault_log));
    g_fault_log.version = AMS_FAULT_LOG_VERSION;
    g_fault_log.entry_size = (uint16_t)sizeof(ams_fault_log_entry_t);
    g_fault_log.next_sequence = 1u;
    ams_safety_memory_barrier();
    /* Publish the magic last so a reset during initialisation cannot make a
     * partially initialised schema look valid on the next boot. */
    g_fault_log.magic = AMS_FAULT_LOG_MAGIC;
    ams_safety_memory_barrier();
}

static void ams_fault_log_recover_raw(void)
{
    uint32_t valid_count = 0u;
    uint32_t newest_index = 0u;
    uint32_t newest_sequence = 0u;
    uint32_t newest_boot_sequence = 0u;
    bool have_newest = false;
    bool needs_compaction = false;

    if(!ams_fault_log_schema_valid())
    {
        /* Version 1 did not contain per-entry integrity metadata. It cannot be
         * distinguished from a torn write, so it is intentionally discarded
         * on the first boot of this schema rather than trusted. */
        ams_fault_log_reset_raw();
        return;
    }

    for(uint32_t index = 0u; index < AMS_FAULT_LOG_DEPTH; index++)
    {
        ams_fault_log_entry_t *entry = &g_fault_log.entry[index];
        bool valid = ams_fault_log_entry_valid(entry);

        if(!valid)
        {
            if(entry->commit != 0u)
            {
                needs_compaction = true;
            }
            continue;
        }

        /* A reset during recovery can leave a second committed copy. Keep one
         * sequence only; duplicate records must not inflate the event count. */
        bool duplicate = false;
        for(uint32_t prior = 0u; prior < index; prior++)
        {
            if(ams_fault_log_entry_valid(&g_fault_log.entry[prior]) &&
               (g_fault_log.entry[prior].sequence == entry->sequence))
            {
                duplicate = true;
                break;
            }
        }
        if(duplicate)
        {
            entry->commit = 0u;
            needs_compaction = true;
            continue;
        }

        valid_count++;
        if(!have_newest ||
           ams_fault_log_sequence_after(entry->sequence, newest_sequence))
        {
            newest_sequence = entry->sequence;
            newest_boot_sequence = entry->boot_sequence;
            newest_index = index;
            have_newest = true;
        }
    }

    if(valid_count == 0u)
    {
        for(uint32_t index = 0u; index < AMS_FAULT_LOG_DEPTH; index++)
        {
            ams_safety_zero_bytes(&g_fault_log.entry[index],
                                  sizeof(g_fault_log.entry[index]));
        }
        g_fault_log.write_index = 0u;
        g_fault_log.count = 0u;
        g_fault_log.next_sequence = 1u;
        return;
    }

    uint32_t expected_write_index =
        (newest_index + 1u) % AMS_FAULT_LOG_DEPTH;
    uint32_t start_index =
        (expected_write_index + AMS_FAULT_LOG_DEPTH - valid_count) %
        AMS_FAULT_LOG_DEPTH;

    for(uint32_t offset = 0u; offset < valid_count; offset++)
    {
        uint32_t index = (start_index + offset) % AMS_FAULT_LOG_DEPTH;
        if(!ams_fault_log_entry_valid(&g_fault_log.entry[index]))
        {
            needs_compaction = true;
            break;
        }
    }

    if(!needs_compaction && (valid_count < AMS_FAULT_LOG_DEPTH))
    {
        for(uint32_t offset = valid_count; offset < AMS_FAULT_LOG_DEPTH; offset++)
        {
            uint32_t index = (start_index + offset) % AMS_FAULT_LOG_DEPTH;
            if(ams_fault_log_entry_valid(&g_fault_log.entry[index]))
            {
                needs_compaction = true;
                break;
            }
        }
    }

    if(needs_compaction)
    {
        uint32_t packed = 0u;

        for(uint32_t read_index = 0u;
            read_index < AMS_FAULT_LOG_DEPTH;
            read_index++)
        {
            if(ams_fault_log_entry_valid(&g_fault_log.entry[read_index]))
            {
                if(read_index != packed)
                {
                    g_fault_log.entry[packed] = g_fault_log.entry[read_index];
                    ams_safety_zero_bytes(&g_fault_log.entry[read_index],
                                          sizeof(g_fault_log.entry[read_index]));
                }
                packed++;
            }
        }

        /* Sort the at-most-32 retained entries oldest-to-newest. Sequence age
         * is modular, so this remains correct across uint32_t rollover. */
        for(uint32_t index = 1u; index < packed; index++)
        {
            ams_fault_log_entry_t key = g_fault_log.entry[index];
            uint32_t key_age = newest_sequence - key.sequence;
            uint32_t insert = index;

            while(insert > 0u)
            {
                uint32_t previous_age =
                    newest_sequence - g_fault_log.entry[insert - 1u].sequence;
                if(previous_age >= key_age)
                {
                    break;
                }
                g_fault_log.entry[insert] = g_fault_log.entry[insert - 1u];
                insert--;
            }
            g_fault_log.entry[insert] = key;
        }

        for(uint32_t index = packed; index < AMS_FAULT_LOG_DEPTH; index++)
        {
            ams_safety_zero_bytes(&g_fault_log.entry[index],
                                  sizeof(g_fault_log.entry[index]));
        }

        valid_count = packed;
        expected_write_index = packed % AMS_FAULT_LOG_DEPTH;
    }

    g_fault_log.count = valid_count;
    g_fault_log.write_index = expected_write_index;
    if((g_fault_log.boot_sequence == 0u) ||
       ams_fault_log_sequence_after(newest_boot_sequence,
                                    g_fault_log.boot_sequence))
    {
        g_fault_log.boot_sequence = newest_boot_sequence;
    }
    g_fault_log.next_sequence =
        ams_fault_log_next_sequence(newest_sequence);
}

static void ams_fault_log_init_if_needed_raw(void)
{
    ams_fault_log_recover_raw();
}

void ams_fault_log_init_if_needed(void)
{
    ams_fault_log_recover_raw();
}

void ams_fault_log_begin_boot(void)
{
    ams_irq_state_t irq_state = ams_safety_irq_save();

    ams_fault_log_init_if_needed();
    g_fault_log.boot_sequence =
        ams_fault_log_next_sequence(g_fault_log.boot_sequence);
    ams_safety_memory_barrier();
    ams_safety_irq_restore(irq_state);
}

void ams_fault_log_event(ams_fault_log_event_t event,
                         uint16_t reason,
                         uint32_t arg0,
                         uint32_t arg1)
{
    ams_irq_state_t irq_state = ams_safety_irq_save();

    ams_fault_log_event_raw_tick(ams_safety_now_tick(),
                                 event,
                                 reason,
                                 arg0,
                                 arg1);

    ams_safety_irq_restore(irq_state);
}

void ams_fault_log_event_at(uint32_t tick, ams_fault_log_event_t event,
                            uint16_t reason, uint32_t arg0, uint32_t arg1)
{
    ams_irq_state_t irq_state = ams_safety_irq_save();
    ams_fault_log_event_raw_tick(tick, event, reason, arg0, arg1);
    ams_safety_irq_restore(irq_state);
}

void ams_fault_log_last_feed_stop(uint32_t boot_sequence, crash_record_t *out)
{
    uint32_t newest = 0u;
    bool found = false;
    for(uint32_t i = 0u; i < AMS_FAULT_LOG_DEPTH; i++)
    {
        const ams_fault_log_entry_t *const e = &g_fault_log.entry[i];
        if(!ams_fault_log_entry_valid(e) || (e->boot_sequence != boot_sequence) ||
           (e->event != (uint16_t)AMS_FAULT_LOG_WATCHDOG_FEED_STOPPED) ||
           (found && !ams_fault_log_sequence_after(e->sequence, newest)))
        {
            continue;
        }
        found = true;
        newest = e->sequence;
        out->reason = (uint8_t)e->reason;
        out->stuck_tasks = e->arg0;
        out->uptime_ms = e->tick;
    }
}

bool ams_fault_log_snapshot(ams_fault_log_t *out)
{
    ams_irq_state_t irq_state;

    if(out == NULL)
    {
        return false;
    }

    irq_state = ams_safety_irq_save();
    ams_fault_log_init_if_needed();
    memcpy(out, &g_fault_log, sizeof(*out));
    ams_safety_irq_restore(irq_state);
    return true;
}

const ams_fault_log_t *ams_fault_log_get(void)
{
    /* Compatibility accessor for diagnostics.  Return a coherent copy rather
     * than exposing the live multi-writer .noinit ring. */
    static ams_fault_log_t snapshot;
    (void)ams_fault_log_snapshot(&snapshot);
    return &snapshot;
}

void ams_fault_log_clear(void)
{
    ams_irq_state_t irq_state = ams_safety_irq_save();
    uint32_t boot_sequence;

    ams_fault_log_init_if_needed();
    boot_sequence = g_fault_log.boot_sequence;
    ams_fault_log_reset_raw();
    g_fault_log.boot_sequence = boot_sequence;
    ams_safety_memory_barrier();
    ams_safety_irq_restore(irq_state);
}

const char *ams_fault_log_event_str(uint16_t event)
{
    switch((ams_fault_log_event_t)event)
    {
    case AMS_FAULT_LOG_BOOT: return "BOOT";
    case AMS_FAULT_LOG_RESET_CAUSE: return "RESET_CAUSE";
    case AMS_FAULT_LOG_PANIC: return "PANIC";
    case AMS_FAULT_LOG_BMS_OK_ASSERTED: return "BMS_OK_ASSERTED";
    case AMS_FAULT_LOG_BMS_OK_DROPPED: return "BMS_OK_DROPPED";
    case AMS_FAULT_LOG_BMS_INHIBIT: return "BMS_INHIBIT";
    case AMS_FAULT_LOG_BMS_RELEASE: return "BMS_RELEASE";
    case AMS_FAULT_LOG_BMS_STOP: return "BMS_STOP";
    case AMS_FAULT_LOG_BMS_SUPERVISOR_DROP: return "BMS_SUPERVISOR_DROP";
    case AMS_FAULT_LOG_BMS_CAN_ISR_DROP: return "BMS_CAN_ISR_DROP";
    case AMS_FAULT_LOG_BMS_CHARGER_RX_DROP: return "BMS_CHARGER_RX_DROP";
    case AMS_FAULT_LOG_BMS_CHARGER_TX_DROP: return "BMS_CHARGER_TX_DROP";
    case AMS_FAULT_LOG_BMS_CHARGER_POLICY_DROP: return "BMS_CHARGER_POLICY_DROP";
    case AMS_FAULT_LOG_VOLTAGE_LATCH: return "VOLTAGE_LATCH";
    case AMS_FAULT_LOG_TEMP_LATCH: return "TEMP_LATCH";
    case AMS_FAULT_LOG_CURRENT_LATCH: return "CURRENT_LATCH";
    case AMS_FAULT_LOG_ADBMS_DIAG_FAIL: return "ADBMS_DIAG_FAIL";
    case AMS_FAULT_LOG_CAN_BUS_OFF: return "CAN_BUS_OFF";
    case AMS_FAULT_LOG_CAN_RECOVERED: return "CAN_RECOVERED";
    case AMS_FAULT_LOG_WATCHDOG_FEED_STOPPED: return "WATCHDOG_FEED_STOPPED";
    case AMS_FAULT_LOG_RTOS_STACK_OVERFLOW: return "RTOS_STACK_OVERFLOW";
    case AMS_FAULT_LOG_RTOS_MALLOC_FAILED: return "RTOS_MALLOC_FAILED";
    case AMS_FAULT_LOG_RTOS_ASSERT_FAILED: return "RTOS_ASSERT_FAILED";
    case AMS_FAULT_LOG_RTOS_LOW_STACK_WARN: return "RTOS_LOW_STACK_WARN";
    case AMS_FAULT_LOG_RTOS_LOW_HEAP_WARN: return "RTOS_LOW_HEAP_WARN";
    case AMS_FAULT_LOG_FAULT_CLEAR_ACCEPTED: return "FAULT_CLEAR_ACCEPTED";
    case AMS_FAULT_LOG_FAULT_CLEAR_REJECTED: return "FAULT_CLEAR_REJECTED";
    case AMS_FAULT_LOG_AIR_FAULT_LATCH: return "AIR_FAULT_LATCH";
    case AMS_FAULT_LOG_STATE_TRANSITION: return "STATE_TRANSITION";
    case AMS_FAULT_LOG_ADBMS_FAULT_CHANGE: return "ADBMS_FAULT_CHANGE";
    case AMS_FAULT_LOG_ADBMS_STATE_TRANSITION: return "ADBMS_STATE_TRANSITION";
    case AMS_FAULT_LOG_ADBMS_DEVICE_RESET: return "ADBMS_DEVICE_RESET";
    case AMS_FAULT_LOG_ADBMS_FAULT_INJECTION: return "ADBMS_FAULT_INJECTION";
    case AMS_FAULT_LOG_REGISTER_CHANGED: return "REGISTER_CHANGED";
#if AMS_CURRENT_STREAM
    case AMS_FAULT_LOG_CURRENT_STREAM: return "CURRENT_STREAM";
#endif
    default: return "UNKNOWN";
    }
}

void ams_fault_log_event_raw_tick(uint32_t tick,
                                  ams_fault_log_event_t event,
                                  uint16_t reason,
                                  uint32_t arg0,
                                  uint32_t arg1)
{
    ams_fault_log_init_if_needed_raw();

    uint32_t index = g_fault_log.write_index % AMS_FAULT_LOG_DEPTH;
    ams_fault_log_entry_t *entry = &g_fault_log.entry[index];
    bool replacing_valid_entry = ams_fault_log_entry_valid(entry);
    uint32_t sequence = g_fault_log.next_sequence;

    if(sequence == 0u)
    {
        sequence = 1u;
    }

    /* Invalidate the destination before changing any payload field. The final
     * commit word is the publication point for this retained record. */
    entry->commit = 0u;
    ams_safety_memory_barrier();
    entry->boot_sequence = g_fault_log.boot_sequence;
    entry->sequence = sequence;
    entry->tick = tick;
    entry->event = (uint16_t)event;
    entry->reason = reason;
    entry->arg0 = arg0;
    entry->arg1 = arg1;
    entry->crc32 = ams_fault_log_entry_crc(entry);
    ams_safety_memory_barrier();
    entry->commit = AMS_FAULT_LOG_ENTRY_COMMIT;
    ams_safety_memory_barrier();

    g_fault_log.write_index = (index + 1u) % AMS_FAULT_LOG_DEPTH;
    if(!replacing_valid_entry && (g_fault_log.count < AMS_FAULT_LOG_DEPTH))
    {
        g_fault_log.count++;
    }
    g_fault_log.next_sequence = ams_fault_log_next_sequence(sequence);
}

#if AMS_HOST_TEST
void ams_safety_host_fault_log_invalidate_entry(uint32_t index)
{
    if(index < AMS_FAULT_LOG_DEPTH)
    {
        g_fault_log.entry[index].commit = 0u;
    }
}

void ams_safety_host_fault_log_corrupt_entry_crc(uint32_t index)
{
    if(index < AMS_FAULT_LOG_DEPTH)
    {
        g_fault_log.entry[index].crc32 ^= 0x00000001u;
    }
}

void ams_safety_host_fault_log_corrupt_metadata(uint32_t write_index,
                                                uint32_t count,
                                                uint32_t next_sequence)
{
    g_fault_log.write_index = write_index;
    g_fault_log.count = count;
    g_fault_log.next_sequence = next_sequence;
}
#endif
