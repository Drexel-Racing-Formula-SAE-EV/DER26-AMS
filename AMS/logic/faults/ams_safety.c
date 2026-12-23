#include "logic/faults/ams_safety.h"

#include <stdio.h>
#include <string.h>

#include "app/app.h"
#include "main.h"
#if !AMS_HOST_TEST
#include "FreeRTOS.h"
#include "task.h"
#endif

extern app_data_t app;

#if defined(__GNUC__) && !defined(AMS_HOST_TEST)
#define AMS_NOINIT __attribute__((section(".noinit")))
#else
#define AMS_NOINIT
#endif

static ams_panic_record_t g_panic_record AMS_NOINIT __attribute__((aligned(32)));
static ams_fault_log_t g_fault_log AMS_NOINIT;
static uint32_t g_reset_flags;
static bool g_watchdog_hw_started;
static bool g_watchdog_runtime_enabled;
static bool g_watchdog_stop_feed_test;
static bool g_panic_active;

#if AMS_ENABLE_IWDG && !AMS_HOST_TEST
static enum
{
    IWDG_START_IDLE,
    IWDG_START_WAIT_CLOCK,
    IWDG_START_WAIT_UPDATE,
} g_iwdg_start_phase;
#endif

typedef uint32_t ams_irq_state_t;

#if AMS_HOST_TEST
static uint32_t g_host_reset_csr;
static uint32_t g_host_cfsr;
static uint32_t g_host_hfsr;
static uint32_t g_host_mmfar;
static uint32_t g_host_bfar;
static bool g_host_bms_forced_low;
static bool g_host_watchdog_start_fail;
#endif


static ams_irq_state_t ams_safety_irq_save(void)
{
#if AMS_HOST_TEST
    return 0u;
#else
    ams_irq_state_t state = __get_PRIMASK();
    __disable_irq();
    __DMB();
    return state;
#endif
}

static void ams_safety_irq_restore(ams_irq_state_t state)
{
#if AMS_HOST_TEST
    (void)state;
#else
    __DMB();
    if((state & 1u) == 0u)
    {
        __enable_irq();
    }
#endif
}


static void ams_safety_zero_bytes(void *ptr, size_t len)
{
    volatile uint8_t *p = (volatile uint8_t *)ptr;
    while(len-- > 0u)
    {
        *p++ = 0u;
    }
}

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

static void ams_panic_record_init_if_needed_raw(void)
{
    if(g_panic_record.magic != AMS_PANIC_RECORD_MAGIC)
    {
        ams_safety_zero_bytes(&g_panic_record, sizeof(g_panic_record));
        g_panic_record.magic = AMS_PANIC_RECORD_MAGIC;
    }
}

static void ams_panic_record_init_if_needed(void)
{
    if(g_panic_record.magic != AMS_PANIC_RECORD_MAGIC)
    {
        memset(&g_panic_record, 0, sizeof(g_panic_record));
        g_panic_record.magic = AMS_PANIC_RECORD_MAGIC;
    }
}


#if !AMS_HOST_TEST
static void ams_safety_enable_gpio_clock(GPIO_TypeDef *port)
{
    if(port == GPIOA) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN; }
    else if(port == GPIOB) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN; }
    else if(port == GPIOC) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN; }
    else if(port == GPIOD) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN; }
    else if(port == GPIOE) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN; }
    else if(port == GPIOF) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOFEN; }
    else if(port == GPIOG) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOGEN; }
    else if(port == GPIOH) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOHEN; }
#if defined(GPIOI) && defined(RCC_AHB1ENR_GPIOIEN)
    else if(port == GPIOI) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOIEN; }
#endif
#if defined(GPIOJ) && defined(RCC_AHB1ENR_GPIOJEN)
    else if(port == GPIOJ) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOJEN; }
#endif
#if defined(GPIOK) && defined(RCC_AHB1ENR_GPIOKEN)
    else if(port == GPIOK) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOKEN; }
#endif
    else { /* Unsupported port: leave hardware defaults. */ }
}

static void ams_safety_force_gpio_output_low(GPIO_TypeDef *port, uint16_t pin_mask)
{
    if((port == NULL) || (pin_mask == 0u))
    {
        return;
    }

    ams_safety_enable_gpio_clock(port);
    __DSB();

    port->BSRR = ((uint32_t)pin_mask << 16u);

    for(uint32_t pos = 0u; pos < 16u; pos++)
    {
        uint32_t bit = (1u << pos);
        if(((uint32_t)pin_mask & bit) != 0u)
        {
            uint32_t shift = pos * 2u;
            port->MODER = (port->MODER & ~(0x3u << shift)) | (0x1u << shift);
            port->OTYPER &= ~bit;
            port->PUPDR &= ~(0x3u << shift);
        }
    }

    port->BSRR = ((uint32_t)pin_mask << 16u);
    __DSB();
    __ISB();
}
#endif

static void ams_fault_log_init_if_needed(void)
{
    ams_fault_log_recover_raw();
}

static void ams_fault_log_begin_boot(void)
{
    ams_irq_state_t irq_state = ams_safety_irq_save();

    ams_fault_log_init_if_needed();
    g_fault_log.boot_sequence =
        ams_fault_log_next_sequence(g_fault_log.boot_sequence);
    ams_safety_memory_barrier();
    ams_safety_irq_restore(irq_state);
}

static void ams_fault_log_event_raw_tick(uint32_t tick,
                                         ams_fault_log_event_t event,
                                         uint16_t reason,
                                         uint32_t arg0,
                                         uint32_t arg1);

/* One clock for the supervisor: heartbeat kicks and boot_tick are RTOS
 * ticks, so the startup grace, heartbeat ages and fault-log stamps must be
 * too. HAL_GetTick() ran a few ms (pre-kernel duration) ahead of the RTOS
 * tick and only worked by accident. Pre-kernel (no RTOS tick yet) falls back
 * to HAL time, like ams_rtos_now_tick_safe(). ISR- and task-safe. */
uint32_t ams_safety_tick_now(void)
{
#if AMS_HOST_TEST
    return osKernelGetTickCount();
#else
    if(xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
    {
        return osKernelGetTickCount();
    }
    return HAL_GetTick();
#endif
}

static uint32_t ams_safety_now_tick(void)
{
    return ams_safety_tick_now();
}

void ams_safety_force_bms_low(void)
{
#if AMS_HOST_TEST
    app.bms_state = false;
    g_host_bms_forced_low = true;
    HAL_GPIO_WritePin(BMS_OK_GPIO_Port, BMS_OK_Pin, GPIO_PIN_RESET);
#else
    app.bms_state = false;
    ams_safety_force_gpio_output_low(BMS_OK_GPIO_Port, BMS_OK_Pin);
#endif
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
    default: return "UNKNOWN";
    }
}

static void ams_fault_log_event_raw_tick(uint32_t tick,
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

static void ams_safety_record_panic(ams_panic_reason_t reason, uintptr_t sp,
                                   uint32_t exception_return)
{
    ams_safety_force_bms_low();
    ams_panic_record_init_if_needed_raw();

    g_panic_active = true;
    g_panic_record.panic_reason = (uint32_t)reason;
    g_panic_record.boot_sequence = g_fault_log.boot_sequence;
    g_panic_record.exception_sp = (uint32_t)sp;
    g_panic_record.exception_return = exception_return;
    g_panic_record.stacked_lr = 0u;
    g_panic_record.stacked_pc = 0u;
    g_panic_record.stacked_xpsr = 0u;
    g_panic_record.frame_valid = 0u;
#if AMS_HOST_TEST
    g_panic_record.cfsr = g_host_cfsr;
    g_panic_record.hfsr = g_host_hfsr;
    g_panic_record.mmfar = g_host_mmfar;
    g_panic_record.bfar = g_host_bfar;
#else
    g_panic_record.cfsr = SCB->CFSR;
    g_panic_record.hfsr = SCB->HFSR;
    g_panic_record.mmfar = SCB->MMFAR;
    g_panic_record.bfar = SCB->BFAR;

    extern uint8_t _ams_ram_start, _estack;
    const uintptr_t low = (uintptr_t)&_ams_ram_start;
    const uintptr_t high = (uintptr_t)&_estack;
    /* ARMv7-M permits basic and FP-extended frames on MSP or PSP (handler
     * mode uses MSP). The eight core words start at SP in either layout.
     * Reject stacking/unstacking or lazy FP stacking error indications. */
    const uint32_t stack_faults = SCB_CFSR_MUNSTKERR_Msk | SCB_CFSR_MSTKERR_Msk |
        SCB_CFSR_MLSPERR_Msk | SCB_CFSR_UNSTKERR_Msk | SCB_CFSR_STKERR_Msk |
        SCB_CFSR_LSPERR_Msk;
    const uint32_t basic_return = exception_return | 0x10u;
    const uintptr_t frame_bytes = (exception_return & 0x10u) ? 32u : 104u;
    if((basic_return == 0xFFFFFFF1u || basic_return == 0xFFFFFFF9u ||
        basic_return == 0xFFFFFFFDu) &&
       (g_panic_record.cfsr & stack_faults) == 0u &&
       (sp & 3u) == 0u && sp >= low && sp < high && frame_bytes <= high - sp)
    {
        const volatile uint32_t *frame = (const volatile uint32_t *)sp;
        /* Keep raw xPSR even for an invalid-state UsageFault. The frame
         * can be readable while the saved execution state is invalid. */
        g_panic_record.stacked_lr = frame[5];
        g_panic_record.stacked_pc = frame[6];
        g_panic_record.stacked_xpsr = frame[7];
        __DMB();
        g_panic_record.frame_valid = 1u;
    }
#endif
    g_panic_record.reset_count++;

    /* Panic context may be HardFault/NMI. Do not depend on HAL, FreeRTOS,
     * mutexes, UART, or scheduler state after the BMS_OK-low write. */
    ams_fault_log_event_raw_tick(0u,
                                 AMS_FAULT_LOG_PANIC,
                                 (uint16_t)reason,
                                 g_panic_record.cfsr,
                                 g_panic_record.hfsr);
}

void ams_safety_panic(ams_panic_reason_t reason)
{
    ams_safety_record_panic(reason, 0u, 0u);
}

void ams_safety_exception_panic(ams_panic_reason_t reason, uintptr_t sp,
                               uint32_t exception_return)
{
    ams_safety_record_panic(reason, sp, exception_return);
#if !AMS_HOST_TEST
    if((SCB->CCR & SCB_CCR_DC_Msk) != 0u)
        SCB_CleanDCache_by_Addr((uint32_t *)&g_panic_record,sizeof(g_panic_record));
    __DSB();
#endif
    for(;;) {}
}

bool ams_safety_panic_active(void)
{
    return g_panic_active;
}

void ams_safety_unexpected_irq_panic_loop(void)
{
#if !AMS_HOST_TEST
    __disable_irq();
#endif
    ams_safety_panic(AMS_PANIC_DEFAULT_HANDLER);
    for(;;)
    {
#if !AMS_HOST_TEST
        __NOP();
#endif
    }
}

void ams_safety_enable_cpu_faults(void)
{
#if !AMS_HOST_TEST
    SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk |
                  SCB_SHCSR_BUSFAULTENA_Msk |
                  SCB_SHCSR_USGFAULTENA_Msk;
#endif
}

void ams_safety_record_reset_cause(void)
{
    ams_panic_record_init_if_needed();
    ams_fault_log_begin_boot();

#if AMS_HOST_TEST
    g_reset_flags = g_host_reset_csr;
#else
    g_reset_flags = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;
#endif

    ams_fault_log_event(AMS_FAULT_LOG_RESET_CAUSE, 0u, g_reset_flags, g_panic_record.panic_reason);
}

void ams_safety_sync_app(app_data_t *data)
{
    if(data == NULL)
    {
        return;
    }

    ams_panic_record_init_if_needed();
    ams_fault_log_init_if_needed();

    data->reset_flags = g_reset_flags;
    data->last_panic_reason = g_panic_record.panic_reason;
    data->safety_panic_count = g_panic_record.reset_count;
    data->watchdog_runtime_enabled = g_watchdog_runtime_enabled;
    data->watchdog_hw_started = g_watchdog_hw_started;
    data->watchdog_last_block_reason = AMS_WATCHDOG_BLOCK_NONE;
}

uint32_t ams_safety_reset_flags(void)
{
    return g_reset_flags;
}

const ams_panic_record_t *ams_safety_panic_record(void)
{
    ams_panic_record_init_if_needed();
    return &g_panic_record;
}

const char *ams_safety_panic_reason_str(uint32_t reason)
{
    switch((ams_panic_reason_t)reason)
    {
    case AMS_PANIC_NONE: return "none";
    case AMS_PANIC_NMI: return "nmi";
    case AMS_PANIC_HARDFAULT: return "hardfault";
    case AMS_PANIC_MEMMANAGE: return "memmanage";
    case AMS_PANIC_BUSFAULT: return "busfault";
    case AMS_PANIC_USAGEFAULT: return "usagefault";
    case AMS_PANIC_ERROR_HANDLER: return "error_handler";
    case AMS_PANIC_ASSERT_FAILED: return "assert_failed";
    case AMS_PANIC_DEFAULT_HANDLER: return "default_handler";
    case AMS_PANIC_SCHEDULER_RETURNED: return "scheduler_returned";
    case AMS_PANIC_TASK_CREATE_FAILED: return "task_create_failed";
    case AMS_PANIC_LIBC_EXIT: return "libc_exit";
    case AMS_PANIC_RTOS_STACK_OVERFLOW: return "rtos_stack_overflow";
    case AMS_PANIC_RTOS_MALLOC_FAILED: return "rtos_malloc_failed";
    case AMS_PANIC_RTOS_ASSERT_FAILED: return "rtos_assert_failed";
    case AMS_PANIC_FAULT_INJECTION_HARDFAULT: return "inject_hardfault";
    case AMS_PANIC_FAULT_INJECTION_BUSFAULT: return "inject_busfault";
    case AMS_PANIC_MUTEX_CREATE_FAILED: return "mutex_create_failed";
    case AMS_PANIC_MUTEX_ACQUIRE_FAILED: return "mutex_acquire_failed";
    case AMS_PANIC_MUTEX_RELEASE_FAILED: return "mutex_release_failed";
    default: return "unknown";
    }
}

void ams_safety_format_reset_flags(uint32_t flags, char *buf, size_t len)
{
    if((buf == NULL) || (len == 0u))
    {
        return;
    }

    (void)snprintf(buf,
                   len,
                   "IWDG=%u WWDG=%u SW=%u PIN=%u BOR=%u POR=%u LPWR=%u raw=0x%08lX",
                   (unsigned)((flags & RCC_CSR_IWDGRSTF) != 0u),
                   (unsigned)((flags & RCC_CSR_WWDGRSTF) != 0u),
                   (unsigned)((flags & RCC_CSR_SFTRSTF) != 0u),
                   (unsigned)((flags & RCC_CSR_PINRSTF) != 0u),
                   (unsigned)((flags & RCC_CSR_BORRSTF) != 0u),
                   (unsigned)((flags & RCC_CSR_PORRSTF) != 0u),
                   (unsigned)((flags & RCC_CSR_LPWRRSTF) != 0u),
                   (unsigned long)flags);
}

const char *ams_safety_watchdog_block_reason_str(uint32_t reason)
{
    switch((ams_watchdog_block_reason_t)reason)
    {
    case AMS_WATCHDOG_BLOCK_NONE: return "none";
    case AMS_WATCHDOG_BLOCK_NOT_ENABLED: return "not_enabled";
    case AMS_WATCHDOG_BLOCK_PANIC: return "panic";
    case AMS_WATCHDOG_BLOCK_STARTUP_GRACE: return "startup_grace";
    case AMS_WATCHDOG_BLOCK_HEARTBEAT: return "heartbeat";
    case AMS_WATCHDOG_BLOCK_ADBMS_STALE: return "adbms_stale";
    case AMS_WATCHDOG_BLOCK_CURRENT_STALE: return "current_stale";
    case AMS_WATCHDOG_BLOCK_TEMP_STALE: return "temp_stale";
    case AMS_WATCHDOG_BLOCK_HARD_FAULT: return "hard_fault";
    case AMS_WATCHDOG_BLOCK_STOP_FEED_TEST: return "stop_feed_test";
    case AMS_WATCHDOG_BLOCK_START_FAILED: return "start_failed";
    case AMS_WATCHDOG_BLOCK_RTOS_INTEGRITY: return "rtos_integrity";
    default: return "unknown";
    }
}

static bool watchdog_start_hw(void)
{
#if !AMS_ENABLE_IWDG
    return false;
#else
    if(g_watchdog_hw_started)
    {
        return true;
    }
#if AMS_HOST_TEST
    if(g_host_watchdog_start_fail)
    {
        return false;
    }
    g_watchdog_hw_started = true;
    return true;
#else
    const uint32_t prescaler_code = 4u; /* /64 */
    uint32_t reload = ((AMS_IWDG_TIMEOUT_MS * 32u) / 64u);
    if(reload == 0u)
    {
        reload = 1u;
    }
    if(reload > 4095u)
    {
        reload = 4095u;
    }
    reload -= 1u;

    /* The update crosses into the LSI clock domain. Leave it pending
     * between calls so a retry cannot restart or rewrite the handshake. */
    const uint32_t update_mask = IWDG_SR_PVU | IWDG_SR_RVU | IWDG_SR_WVU;
    const ams_irq_state_t irq = ams_safety_irq_save();
    if(g_iwdg_start_phase == IWDG_START_IDLE)
    {
        IWDG->KR = 0xCCCCu;
        g_iwdg_start_phase = IWDG_START_WAIT_CLOCK;
    }

    if(g_iwdg_start_phase == IWDG_START_WAIT_CLOCK &&
       (RCC->CSR & RCC_CSR_LSIRDY) != 0u && (IWDG->SR & update_mask) == 0u)
    {
        IWDG->KR = 0x5555u;
        IWDG->PR = prescaler_code;
        IWDG->RLR = reload;
        g_iwdg_start_phase = IWDG_START_WAIT_UPDATE;
        ams_safety_irq_restore(irq);
        return false;
    }

    if(!g_watchdog_hw_started && g_iwdg_start_phase == IWDG_START_WAIT_UPDATE &&
       (IWDG->SR & update_mask) == 0u &&
       IWDG->PR == prescaler_code && IWDG->RLR == reload)
    {
        IWDG->KR = 0xAAAAu;
        g_watchdog_hw_started = true;
    }
    ams_safety_irq_restore(irq);
    return g_watchdog_hw_started;
#endif
#endif
}

static void watchdog_feed_hw(void)
{
#if AMS_ENABLE_IWDG
#if AMS_HOST_TEST
    /* Host tests only count feeds through app_data_t. */
#else
    if(g_watchdog_hw_started)
    {
        IWDG->KR = 0xAAAAu;
    }
#endif
#endif
}

void ams_safety_watchdog_enable_runtime(app_data_t *data, bool enable)
{
#if AMS_ENABLE_IWDG
    /* Enabling the watchdog is intentionally irreversible until reset.  Once
     * hardware has started, a request to disable the software gate would only
     * guarantee an unexpected reset, so retain the enabled state. */
    if(enable)
    {
        g_watchdog_runtime_enabled = true;
        (void)watchdog_start_hw();
    }
    else if(!g_watchdog_hw_started
#if !AMS_HOST_TEST
            && g_iwdg_start_phase == IWDG_START_IDLE
#endif
    )
    {
        g_watchdog_runtime_enabled = false;
    }
#else
    (void)enable;
    g_watchdog_runtime_enabled = false;
#endif

    if(data != NULL)
    {
        data->watchdog_runtime_enabled = g_watchdog_runtime_enabled;
        data->watchdog_hw_started = g_watchdog_hw_started;
    }
}

void ams_safety_watchdog_boot_arm(app_data_t *data)
{
#if AMS_ENABLE_IWDG
    ams_safety_watchdog_enable_runtime(data, true);
#else
    (void)data;
#endif
}

bool ams_safety_watchdog_hw_started(void)
{
    return g_watchdog_hw_started;
}

bool ams_safety_watchdog_ok(const app_data_t *data)
{
    uint32_t now;
    bool startup_grace;

    if(data == NULL)
    {
        return false;
    }

    now = ams_safety_now_tick();
    startup_grace = (now - data->heartbeat.boot_tick) < AMS_HEARTBEAT_STARTUP_GRACE_MS;

    if(!g_watchdog_runtime_enabled)
    {
        return false;
    }
    if(!g_watchdog_hw_started)
    {
        return false;
    }
    if(g_panic_active)
    {
        return false;
    }
#if AMS_FAULT_INJECTION_CLI
    if(g_watchdog_stop_feed_test)
    {
        return false;
    }
#endif
    if(startup_grace)
    {
        return false;
    }
    /* IWDG is a software-liveness watchdog. Battery, sensor, charger, CAN,
     * ADBMS and other external/process faults independently force BMS_OK low,
     * but a healthy supervisor must remain alive to preserve diagnostics and
     * avoid reset loops that cannot repair the physical fault. */
    if(data->task_heartbeat_fault || (data->heartbeat.safety_stale_mask != 0u))
    {
        return false;
    }
    if(data->rtos_fault || data->rtos_stack_critical)
    {
        return false;
    }

    return true;
}

void ams_safety_watchdog_task_update(app_data_t *data)
{
    uint32_t now;
    ams_watchdog_block_reason_t reason = AMS_WATCHDOG_BLOCK_NONE;

    if(data == NULL)
    {
        return;
    }

    now = ams_safety_now_tick();
    data->watchdog_runtime_enabled = g_watchdog_runtime_enabled;
    data->watchdog_hw_started = g_watchdog_hw_started;

    if(!g_watchdog_runtime_enabled)
    {
        reason = AMS_WATCHDOG_BLOCK_NOT_ENABLED;
    }
    else if(g_panic_active)
    {
        reason = AMS_WATCHDOG_BLOCK_PANIC;
    }
#if AMS_FAULT_INJECTION_CLI
    else if(g_watchdog_stop_feed_test)
    {
        reason = AMS_WATCHDOG_BLOCK_STOP_FEED_TEST;
    }
#endif
    else if((now - data->heartbeat.boot_tick) < AMS_HEARTBEAT_STARTUP_GRACE_MS)
    {
        reason = AMS_WATCHDOG_BLOCK_STARTUP_GRACE;
    }
    else if(data->task_heartbeat_fault || (data->heartbeat.safety_stale_mask != 0u))
    {
        reason = AMS_WATCHDOG_BLOCK_HEARTBEAT;
    }
    else if(data->rtos_fault || data->rtos_stack_critical)
    {
        reason = AMS_WATCHDOG_BLOCK_RTOS_INTEGRITY;
    }

    if((reason == AMS_WATCHDOG_BLOCK_NONE) ||
       (reason == AMS_WATCHDOG_BLOCK_STARTUP_GRACE))
    {
        if(!g_watchdog_hw_started)
        {
            (void)watchdog_start_hw();
            data->watchdog_hw_started = g_watchdog_hw_started;
        }
        if(g_watchdog_hw_started)
        {
            watchdog_feed_hw();
            if(data->watchdog_feed_count != UINT32_MAX)
            {
                data->watchdog_feed_count++;
            }
            data->watchdog_last_feed_tick = now;
            data->watchdog_last_block_reason = (uint32_t)reason;
            return;
        }

        /* Never report a software feed when the hardware start handshake did
         * not complete.  This condition also keeps BMS_OK inhibited. */
        reason = AMS_WATCHDOG_BLOCK_START_FAILED;
    }

    data->watchdog_last_block_reason = (uint32_t)reason;

    /* Disabled/default and startup-grace states are status, not fault-log
     * events. Only count/log feed stoppage after the runtime watchdog gate
     * is enabled and the block reason represents an actual health problem. */
    if((reason != AMS_WATCHDOG_BLOCK_NOT_ENABLED) &&
       (reason != AMS_WATCHDOG_BLOCK_STARTUP_GRACE))
    {
        if(data->watchdog_block_count != UINT32_MAX)
        {
            data->watchdog_block_count++;
        }
        if(data->watchdog_last_logged_block_reason != (uint32_t)reason)
        {
            data->watchdog_last_logged_block_reason = (uint32_t)reason;
            ams_fault_log_event(AMS_FAULT_LOG_WATCHDOG_FEED_STOPPED,
                                (uint16_t)reason,
                                data->heartbeat.safety_stale_mask,
                                data->watchdog_block_count);
        }
    }
}

#if AMS_FAULT_INJECTION_CLI
void ams_safety_fault_inject_hardfault(void)
{
    ams_safety_panic(AMS_PANIC_FAULT_INJECTION_HARDFAULT);
}

void ams_safety_fault_inject_busfault(void)
{
    ams_safety_panic(AMS_PANIC_FAULT_INJECTION_BUSFAULT);
}

void ams_safety_watchdog_stop_feed_for_test(bool stop)
{
    g_watchdog_stop_feed_test = stop;
}
#endif

#if AMS_HOST_TEST
void ams_safety_host_reset_state(void)
{
    memset(&g_panic_record, 0, sizeof(g_panic_record));
    memset(&g_fault_log, 0, sizeof(g_fault_log));
    g_reset_flags = 0u;
    g_watchdog_hw_started = false;
    g_watchdog_runtime_enabled = false;
    g_watchdog_stop_feed_test = false;
    g_panic_active = false;
    g_host_reset_csr = 0u;
    g_host_cfsr = 0u;
    g_host_hfsr = 0u;
    g_host_mmfar = 0u;
    g_host_bfar = 0u;
    g_host_bms_forced_low = false;
    g_host_watchdog_start_fail = false;
}

void ams_safety_host_set_reset_csr(uint32_t csr)
{
    g_host_reset_csr = csr;
}

void ams_safety_host_set_fault_regs(uint32_t cfsr, uint32_t hfsr, uint32_t mmfar, uint32_t bfar)
{
    g_host_cfsr = cfsr;
    g_host_hfsr = hfsr;
    g_host_mmfar = mmfar;
    g_host_bfar = bfar;
}

bool ams_safety_host_bms_forced_low(void)
{
    return g_host_bms_forced_low;
}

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
