/*
 * safety_hw.h
 * Author: Mahad Faisal* (2026)
 *
 * The registers behind ams_safety.c, which includes it after its other headers.
 * The PC tests have their own version in host_tests/standin/.
 */
#ifndef SAFETY_HW_H
#define SAFETY_HW_H

static inline ams_irq_state_t safety_hw_irq_off(void)
{
    const ams_irq_state_t state = __get_PRIMASK();
    __disable_irq();
    __DMB();
    return state;
}

static inline void safety_hw_irq_restore(ams_irq_state_t state)
{
    __DMB();
    if((state & 1u) == 0u)
    {
        __enable_irq();
    }
}

static inline void ams_safety_enable_gpio_clock(GPIO_TypeDef *port)
{
    if(port == GPIOA) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN; }
    else if(port == GPIOB) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN; }
    else if(port == GPIOC) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN; }
    else if(port == GPIOD) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN; }
    else if(port == GPIOE) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN; }
    else if(port == GPIOF) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOFEN; }
    else if(port == GPIOG) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOGEN; }
    else if(port == GPIOH) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOHEN; }
    else if(port == GPIOI) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOIEN; }
    else if(port == GPIOJ) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOJEN; }
    else if(port == GPIOK) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOKEN; }
    else { /* Unsupported port: leave hardware defaults. */ }
}

static inline void ams_safety_force_gpio_output_low(GPIO_TypeDef *port, uint16_t pin_mask)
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

/* Fault registers, and the stacked registers if there is a frame that can be read. */
static inline void safety_hw_cpu_fault(ams_panic_record_t *record, uintptr_t sp,
                                       uint32_t exception_return)
{
    record->cfsr = SCB->CFSR;
    record->hfsr = SCB->HFSR;
    record->mmfar = SCB->MMFAR;
    record->bfar = SCB->BFAR;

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
       (record->cfsr & stack_faults) == 0u &&
       (sp & 3u) == 0u && sp >= low && sp < high && frame_bytes <= high - sp)
    {
        const volatile uint32_t *frame = (const volatile uint32_t *)sp;
        /* Keep raw xPSR even for an invalid-state UsageFault. The frame
         * can be readable while the saved execution state is invalid. */
        record->stacked_lr = frame[5];
        record->stacked_pc = frame[6];
        record->stacked_xpsr = frame[7];
        __DMB();
        record->frame_valid = 1u;
    }
}

static inline void safety_hw_calls(crash_calls_t *calls, ams_panic_reason_t reason,
                                   uintptr_t frame, uint32_t exception_return, uint32_t boot)
{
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
    calls->crc = ~calls->crc;
    calls->count = call_stack_read(task, place.sp, calls->address, CRASH_CALLS_MAX);
    crash_calls_seal(calls, CRASH_BOARD_AMS, boot);
    __DSB();
}

/* Out of the data cache into RAM, which a reset keeps. */
static inline void safety_hw_save(void *data, int32_t size)
{
    if((SCB->CCR & SCB_CCR_DC_Msk) != 0u) SCB_CleanDCache_by_Addr((uint32_t *)data, size);
    __DSB();
}

static inline void safety_hw_reset(bool reset)
{
    __DSB();
    if((SCB->CCR & SCB_CCR_DC_Msk) != 0u) SCB_CleanDCache();
    if(reset) NVIC_SystemReset();
}

static inline void safety_hw_cpu_faults_on(void)
{
    SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk |
                  SCB_SHCSR_BUSFAULTENA_Msk |
                  SCB_SHCSR_USGFAULTENA_Msk;
}

/* Why the chip started. Reading clears it. */
static inline uint32_t safety_hw_reset_flags(void)
{
    const uint32_t flags = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;
    return flags;
}

#endif
