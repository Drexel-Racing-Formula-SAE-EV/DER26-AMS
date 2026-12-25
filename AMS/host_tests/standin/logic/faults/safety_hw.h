/*
 * safety_hw.h
 * Author: Mahad Faisal* (2026)
 *
 * PC tests: stands in for logic/faults/safety_hw.h. No registers, and the tests set
 * and read what the board would.
 */
#ifndef SAFETY_HW_H
#define SAFETY_HW_H

#include "app/app.h"
#include "FreeRTOS.h"
#include "task.h"

#define xTaskGetSchedulerState() taskSCHEDULER_RUNNING
#define timeline_init(board, image, watchdog) ((void)(watchdog))
#define timeline_freeze(why, detail) false
#define late_timer_waits_for(task) 0u
#define call_stack_read(task, sp, address, count) 0u
#undef __DSB
#undef __DMB
#define __DSB() ((void)0)
#define __DMB() __asm__ volatile("" ::: "memory")

static uint32_t g_host_reset_csr;
static uint32_t g_host_reset_count;
static uint32_t g_host_cfsr;
static uint32_t g_host_hfsr;
static uint32_t g_host_mmfar;
static uint32_t g_host_bfar;
static bool g_host_bms_forced_low;

static inline ams_irq_state_t safety_hw_irq_off(void) { return 0u; }
static inline void safety_hw_irq_restore(ams_irq_state_t state) { (void)state; }
static inline void safety_hw_save(void *data, int32_t size) { (void)data; (void)size; }
static inline void safety_hw_reset(bool reset) { if(reset) g_host_reset_count++; }
static inline void safety_hw_cpu_faults_on(void) { }
static inline uint32_t safety_hw_reset_flags(void) { return g_host_reset_csr; }

static inline void ams_safety_force_gpio_output_low(GPIO_TypeDef *port, uint16_t pin_mask)
{
    g_host_bms_forced_low = true;
    HAL_GPIO_WritePin(port, pin_mask, GPIO_PIN_RESET);
}

static inline void safety_hw_cpu_fault(ams_panic_record_t *record, uintptr_t sp,
                                       uint32_t exception_return)
{
    (void)sp;
    (void)exception_return;
    record->cfsr = g_host_cfsr;
    record->hfsr = g_host_hfsr;
    record->mmfar = g_host_mmfar;
    record->bfar = g_host_bfar;
}

static inline void safety_hw_calls(crash_calls_t *calls, ams_panic_reason_t reason,
                                   uintptr_t frame, uint32_t exception_return, uint32_t boot)
{
    (void)calls;
    (void)reason;
    (void)frame;
    (void)exception_return;
    (void)boot;
}

#endif
