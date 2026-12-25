/**
 * @file ams_safety.c
 * @brief Panic handling, forcing BMS_OK low, CPU faults, reset cause and the panic record.
 */

#include "logic/faults/ams_safety.h"
#include "logic/faults/ams_safety_internal.h"

#include <stdio.h>
#include <string.h>

#include "app/app.h"
#if !AMS_HOST_TEST
#include "FreeRTOS.h"
#include "task.h"
#endif

extern app_data_t app;

static ams_panic_record_t g_panic_record AMS_NOINIT __attribute__((aligned(32)));
static uint32_t g_reset_flags;
/* How the last run ended: the newest record, new or not. */
static crash_record_t g_crash;
static bool g_crash_new;
static crash_calls_t g_last_calls;
static crash_calls_t g_calls AMS_NOINIT;    /* its sequence is the number of the run */
static crash_times_t g_crash_times AMS_NOINIT __attribute__((aligned(32)));
/* Payload CRC of the image that runs, for a watchdog reset. */
static struct { uint32_t crc, check; } g_run_image AMS_NOINIT;
/* Where the program was when the watchdog refreshes stopped. */
static struct { uint32_t boot, pc, lr, check, waits_for; } g_late AMS_NOINIT;
bool g_panic_active;

#if AMS_HOST_TEST
static uint32_t g_host_reset_csr;
static uint32_t g_host_reset_count;
static uint32_t g_host_cfsr;
static uint32_t g_host_hfsr;
static uint32_t g_host_mmfar;
static uint32_t g_host_bfar;
static bool g_host_bms_forced_low;
#endif

ams_irq_state_t ams_safety_irq_save(void)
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

void ams_safety_irq_restore(ams_irq_state_t state)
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

void ams_safety_zero_bytes(void *ptr, size_t len)
{
    volatile uint8_t *p = (volatile uint8_t *)ptr;
    while(len-- > 0u)
    {
        *p++ = 0u;
    }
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

uint32_t ams_safety_now_tick(void)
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

/* caller: used as PC when there is no exception frame. */
static void ams_safety_record_panic(ams_panic_reason_t reason, uintptr_t sp,
                                   uint32_t exception_return, const void *caller,
                                   uint32_t detail)
{
    ams_safety_force_bms_low();
    ams_panic_record_init_if_needed_raw();

    g_panic_active = true;
    g_panic_record.panic_reason = (uint32_t)reason;
    g_panic_record.boot_sequence = g_fault_log.boot_sequence;
    g_panic_record.exception_sp = (uint32_t)sp;
    g_panic_record.exception_return = exception_return;
    g_panic_record.stacked_lr = 0u;
    g_panic_record.stacked_pc = (uint32_t)(uintptr_t)caller;
    g_panic_record.uptime_ms = HAL_GetTick();
    g_panic_record.firmware_crc = crash_image_crc();
    g_panic_record.detail = detail;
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

/* Which functions led here. The record is saved already. frame: of the exception, 0:
 * none, then from the caller. */
static void save_calls(ams_panic_reason_t reason, uintptr_t frame, uint32_t exception_return)
{
#if AMS_HOST_TEST
    (void)reason;
    (void)frame;
    (void)exception_return;
#else
    TaskHandle_t const task = (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) ?
                              xTaskGetCurrentTaskHandle() : NULL;
    late_place_t place = {0};
    if(frame != 0u)
    {
        (void)late_timer_frame(frame, exception_return, &place);
    }
    else if(reason == AMS_PANIC_RTOS_STACK_OVERFLOW)
    {
        /* The scheduler finds this after it saved the task. */
        (void)late_timer_waiting(task, &place);
    }
    (void)timeline_freeze(TIMELINE_CRASH, (uint8_t)reason);
    g_calls.crc = ~g_calls.crc;
    g_calls.count = call_stack_read(task, place.sp, g_calls.address, CRASH_CALLS_MAX);
    crash_calls_seal(&g_calls, CRASH_BOARD_AMS, g_fault_log.boot_sequence);
    __DSB();
#endif
}

/* The record is saved and BMS_OK is low. Returns when the watchdog has to do it. */
static void panic_reset(void)
{
#if AMS_VEHICLE_60S
    const bool reset = crash_may_reset(&g_crash_times, HAL_GetTick());
#if AMS_HOST_TEST
    if(reset) g_host_reset_count++;
#else
    __DSB();
    if((SCB->CCR & SCB_CCR_DC_Msk) != 0u) SCB_CleanDCache();
    if(reset) NVIC_SystemReset();
#endif
#endif
}

void ams_safety_panic_at(ams_panic_reason_t reason, const void *caller, uint32_t detail)
{
    ams_safety_record_panic(reason, 0u, 0u, caller, detail);
    save_calls(reason, 0u, 0u);
    panic_reset();
}

void ams_safety_panic(ams_panic_reason_t reason)
{
    ams_safety_panic_at(reason, __builtin_return_address(0), 0u);
}

void ams_safety_exception_panic(ams_panic_reason_t reason, uintptr_t sp,
                               uint32_t exception_return)
{
    ams_safety_record_panic(reason, sp, exception_return, NULL, 0u);
#if !AMS_HOST_TEST
    if((SCB->CCR & SCB_CCR_DC_Msk) != 0u)
        SCB_CleanDCache_by_Addr((uint32_t *)&g_panic_record,sizeof(g_panic_record));
    __DSB();
#endif
    save_calls(reason, sp, exception_return);
    panic_reset();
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

#if !AMS_HOST_TEST
/* Interrupt of late_timer.c. The error task refreshes the watchdog. */
TaskHandle_t late_timer_suspect(void)
{
    const uint16_t stuck = app.heartbeat.safety_stale_mask;
    if((stuck & (AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_ADBMS) | AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_TEMP))) != 0u)
    {
        return app.adbms_task;
    }
    if((stuck & AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_CURRENT)) != 0u) return app.current_task;
    if((stuck & AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_CAN)) != 0u) return app.canbus_task;
    if((stuck & AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_IMD)) != 0u) return app.imd_task;
    if((stuck & AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_FAN)) != 0u) return app.fan_task;
    if((stuck & AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_ESTIMATOR)) != 0u) return app.estimator_task;
    return app.error_task;
}

void late_timer_save(const late_place_t *place, TaskHandle_t task)
{
    if(place == NULL)
    {
        g_late.check = 0u;
        g_calls.crc = ~g_calls.crc;
        return;
    }
    g_late.boot = g_fault_log.boot_sequence;
    g_late.pc = place->pc;
    g_late.lr = place->lr;
    g_late.waits_for = late_timer_waits_for(task);
    g_late.check = ~(g_late.boot ^ g_late.pc ^ g_late.lr);
    g_calls.count = call_stack_read(task, place->sp, g_calls.address, CRASH_CALLS_MAX);
    crash_calls_seal(&g_calls, CRASH_BOARD_AMS, g_fault_log.boot_sequence);
    (void)timeline_freeze(TIMELINE_WATCHDOG, 0u);
    __DSB();
}
#endif

/* A panic or a watchdog reset in the last run makes a new crash record. */
static void collect_last_crash(void)
{
    const uint32_t last_boot = g_fault_log.boot_sequence - 1u;
    const bool cold = (g_reset_flags & (RCC_CSR_PORRSTF | RCC_CSR_BORRSTF)) != 0u;
    memset(&g_crash, 0, sizeof(g_crash));
    g_crash.board = CRASH_BOARD_AMS;
    g_crash.reset_flags = (uint8_t)(g_reset_flags >> 24u);
    g_crash.boot = last_boot;
    if((g_panic_record.panic_reason != (uint32_t)AMS_PANIC_NONE) &&
       (g_panic_record.boot_sequence == last_boot))
    {
        g_crash.kind = CRASH_PANIC;
        g_crash.reason = (uint8_t)g_panic_record.panic_reason;
        g_crash.uptime_ms = g_panic_record.uptime_ms;
        g_crash.pc = g_panic_record.stacked_pc;
        g_crash.lr = g_panic_record.stacked_lr;
        g_crash.cfsr = g_panic_record.cfsr;
        g_crash.hfsr = g_panic_record.hfsr;
        g_crash.firmware_crc = g_panic_record.firmware_crc;
        g_crash.detail = (g_panic_record.cfsr & SCB_CFSR_BFARVALID_Msk) ? g_panic_record.bfar :
                         (g_panic_record.cfsr & SCB_CFSR_MMARVALID_Msk) ? g_panic_record.mmfar :
                         g_panic_record.detail;
    }
    else if(!cold && ((g_reset_flags & RCC_CSR_IWDGRSTF) != 0u))
    {
        g_crash.kind = CRASH_WATCHDOG;
        ams_fault_log_last_feed_stop(last_boot, &g_crash);
        g_crash.firmware_crc = (g_run_image.check == ~g_run_image.crc) ? g_run_image.crc : 0u;
        if((g_late.boot == last_boot) && (g_late.check == ~(g_late.boot ^ g_late.pc ^ g_late.lr)))
        {
            g_crash.pc = g_late.pc;
            g_crash.lr = g_late.lr;
            g_crash.detail = g_late.waits_for;
        }
    }
    g_late.check = 0u;
    g_crash_new = g_crash.kind != CRASH_NONE;
    memset(&g_last_calls, 0, sizeof(g_last_calls));
    if(g_crash_new && crash_calls_valid(&g_calls) && (g_calls.sequence == last_boot))
    {
        g_last_calls = g_calls;
    }
    g_calls.crc = ~g_calls.crc;
    g_run_image.crc = crash_image_crc();
    g_run_image.check = ~g_run_image.crc;
}

/* Before the scheduler, BMS_OK low: copy a new record to flash. Without one, the
 * newest record there is the last crash. */
void ams_safety_store_last_crash(const crash_flash_t *flash)
{
#if !AMS_HOST_TEST
    const bool cold = (g_reset_flags & (RCC_CSR_PORRSTF | RCC_CSR_BORRSTF)) != 0u;
    timeline_init(CRASH_BOARD_AMS, crash_image_crc(), !cold && ((g_reset_flags & RCC_CSR_IWDGRSTF) != 0u));
#endif
    if(!g_crash_new)
    {
        if(crash_log_read(flash, 0u, &g_crash)) (void)crash_calls_read(flash, g_crash.sequence, &g_last_calls);
        return;
    }
    (void)crash_log_append(flash, &g_crash);
    if(g_last_calls.count != 0u)
    {
        crash_calls_seal(&g_last_calls, CRASH_BOARD_AMS, g_crash.sequence);
        (void)crash_calls_append(flash, &g_last_calls);
    }
    g_crash_new = false;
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

    collect_last_crash();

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

const crash_record_t *ams_safety_last_crash(void)
{
    return (g_crash.kind != CRASH_NONE) ? &g_crash : NULL;
}

const crash_calls_t *ams_safety_last_calls(void)
{
    return (g_last_calls.count != 0u) ? &g_last_calls : NULL;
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
    case AMS_PANIC_CLOCK: return "clock";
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

#if AMS_FAULT_INJECTION_CLI
void ams_safety_fault_inject_hardfault(void)
{
    ams_safety_panic(AMS_PANIC_FAULT_INJECTION_HARDFAULT);
}

void ams_safety_fault_inject_busfault(void)
{
    ams_safety_panic(AMS_PANIC_FAULT_INJECTION_BUSFAULT);
}
#endif

#if AMS_HOST_TEST
void ams_safety_host_reset_state(void)
{
    memset(&g_panic_record, 0, sizeof(g_panic_record));
    memset(&g_fault_log, 0, sizeof(g_fault_log));
    memset(&g_crash_times, 0, sizeof(g_crash_times));
    memset(&g_crash, 0, sizeof(g_crash));
    memset(&g_calls, 0, sizeof(g_calls));
    memset(&g_last_calls, 0, sizeof(g_last_calls));
    g_crash_new = false;
    g_host_reset_count = 0u;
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

uint32_t ams_safety_host_reset_count(void)
{
    return g_host_reset_count;
}

bool ams_safety_host_bms_forced_low(void)
{
    return g_host_bms_forced_low;
}
#endif
