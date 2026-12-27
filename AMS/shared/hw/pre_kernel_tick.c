/*
 * Pre-kernel HAL time base.
 *
 * Before osKernelStart() every IRQ at or below configMAX_SYSCALL_INTERRUPT_PRIORITY
 * is masked: the first FreeRTOS object created leaves BASEPRI raised until the
 * scheduler starts, and main() now raises it explicitly (pre_kernel_mask_irqs()).
 * The HAL tick timer (TICK_INT_PRIORITY 15) is therefore masked during all
 * pre-kernel peripheral bring-up, uwTick freezes, HAL_Delay() never returns
 * and every HAL timeout (CAN start INAK, I2C busy, SPI, ADC, IWDG) can only
 * succeed or hang - it can never time out.
 *
 * While the scheduler is not started and the tick IRQ is masked, HAL_GetTick()
 * advances from the DWT cycle counter instead. uwTick itself is never written,
 * so the post-start HAL epoch (and its fixed offset to the RTOS tick) is
 * unchanged. Timestamps taken pre-kernel are at most the pre-kernel duration
 * "ahead"; post-start ages computed from them wrap large, i.e. they read as
 * expired, which is the conservative direction.
 * Author: Mahad Faisal* (2026)
 */
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

#if defined(__arm__) && !defined(ECU_HOST_TEST) && !defined(AMS_HOST_TEST)

static uint32_t s_cyc_last;
static uint32_t s_cyc_rem;
static uint32_t s_virtual_ms;
static uint8_t s_dwt_synced;

static int pre_kernel_tick_irq_masked(void)
{
    if(__get_IPSR() != 0u)
    {
        return 0;
    }
    if(__get_PRIMASK() != 0u)
    {
        return 1;
    }
    const uint32_t basepri = __get_BASEPRI();
    return (basepri != 0u) &&
           (basepri <= ((uint32_t)TICK_INT_PRIORITY << (8u - __NVIC_PRIO_BITS)));
}

void pre_kernel_mask_irqs(void)
{
    /* Same mask FreeRTOS applies; the first task start (SVC) clears it. */
    __set_BASEPRI(configMAX_SYSCALL_INTERRUPT_PRIORITY);
    __DSB();
    __ISB();
}

uint32_t HAL_GetTick(void)
{
#if defined(ECU_LOGGER_CONTAINED) && ECU_LOGGER_CONTAINED
    /* The SD logger without privileges may not ask the kernel, which is running then. */
    if((__get_CONTROL() & 1u) != 0u) return uwTick;
#endif
    if((xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) ||
       !pre_kernel_tick_irq_masked())
    {
        s_dwt_synced = 0u;
        return uwTick;
    }

    if((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0u)
    {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->LAR = 0xC5ACCE55u;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
        s_dwt_synced = 0u;
    }

    const uint32_t now = DWT->CYCCNT;
    const uint32_t cycles_per_ms = (SystemCoreClock >= 1000u) ?
                                   (SystemCoreClock / 1000u) : 1u;
    if(s_dwt_synced == 0u)
    {
        s_cyc_last = now;
        s_cyc_rem = 0u;
        s_dwt_synced = 1u;
        return uwTick + s_virtual_ms;
    }

    const uint32_t delta = now - s_cyc_last;
    s_cyc_last = now;
    if(delta > SystemCoreClock)
    {
        /* CYCCNT was reset/re-enabled by other code, or the caller went >1 s
         * without polling: resync and under-count (timeouts only get longer). */
        s_cyc_rem = 0u;
        return uwTick + s_virtual_ms;
    }

    const uint64_t acc = (uint64_t)s_cyc_rem + delta;
    s_virtual_ms += (uint32_t)(acc / cycles_per_ms);
    s_cyc_rem = (uint32_t)(acc % cycles_per_ms);
    return uwTick + s_virtual_ms;
}

#else

void pre_kernel_mask_irqs(void)
{
}

#endif
