/* late_timer.c - see late_timer.h. IDENTICAL COPY in DER26-AMS and DER26-ECU.
 * Author: Mahad Faisal* (2026) */
#include "shared/diag/late_timer.h"

#include <stddef.h>

#include "main.h"

#define RAM_START   0x20000000u
#define RAM_END     0x20080000u
#define TICKS_PER_MS 10u
#define NO_FPU      0x10u    /* in the return code: no floating-point registers saved */

static bool running, noted;

bool late_timer_frame(uintptr_t frame, uint32_t exc_return, late_place_t *out)
{
    const uint32_t bytes = ((exc_return & NO_FPU) != 0u) ? 32u : 104u;
    if(((frame & 3u) != 0u) || (frame < RAM_START) || (frame > (RAM_END - bytes)))
    {
        return false;
    }
    const uint32_t *const r = (const uint32_t *)frame; /* r0-r3, r12, lr, pc, xpsr */
    out->lr = r[5];
    out->pc = r[6];
    /* Bit 9 of xPSR: one more word to align the stack. */
    out->sp = (uint32_t)(frame + bytes + (((r[7] >> 9u) & 1u) * 4u));
    return true;
}

bool late_timer_waiting(TaskHandle_t task, late_place_t *out)
{
    /* The scheduler pushes r4-r11, the return code, and s16-s31 if used. */
    const uintptr_t handle = (uintptr_t)task;
    if((handle < RAM_START) || (handle > (RAM_END - sizeof(StaticTask_t))) || ((handle & 3u) != 0u))
    {
        return false;
    }
    const uintptr_t top = (uintptr_t)((const StaticTask_t *)handle)->pxDummy1; /* pxTopOfStack */
    if((top < RAM_START) || (top > (RAM_END - 36u)) || ((top & 3u) != 0u))
    {
        return false;
    }
#if defined(portUSING_MPU_WRAPPERS) && (portUSING_MPU_WRAPPERS == 1)
    /* That port keeps them in the task's own block; the last words are PSP and the frame. */
    const uint32_t *const saved = (const uint32_t *)top;
    out->lr = saved[-3];
    out->pc = saved[-2];
    out->sp = saved[-9] + (((saved[-10] & NO_FPU) != 0u) ? 32u : 104u) + (((saved[-1] >> 9u) & 1u) * 4u);
    return true;
#else
    const uint32_t exc_return = ((const uint32_t *)top)[8];
    return late_timer_frame(top + 36u + (((exc_return & NO_FPU) != 0u) ? 0u : 64u), exc_return, out);
#endif
}

uint32_t late_timer_waits_for(TaskHandle_t task)
{
    const uintptr_t handle = (uintptr_t)task;
    if((handle < RAM_START) || (handle > (RAM_END - sizeof(StaticTask_t))) || ((handle & 3u) != 0u))
    {
        return 0u;
    }
    /* xEventListItem, else xStateListItem; the last word of an item is its list. */
    const StaticListItem_t *const item = ((const StaticTask_t *)handle)->xDummy3;
    const void *const list = (item[1].pvDummy3[3] != NULL) ? item[1].pvDummy3[3] : item[0].pvDummy3[3];
    return (uint32_t)(uintptr_t)list;
}

void late_timer_start(uint32_t watchdog_ms)
{
    if(running)
    {
        return;
    }
    __HAL_RCC_TIM6_CLK_ENABLE();
    TIM6->CR1 = TIM_CR1_OPM | TIM_CR1_URS;  /* once, until the next refresh */
    TIM6->PSC = ((2u * HAL_RCC_GetPCLK1Freq()) / (1000u * TICKS_PER_MS)) - 1u;
    TIM6->ARR = ((watchdog_ms * TICKS_PER_MS * 6u) / 10u) - 1u;
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0u;
    TIM6->DIER = TIM_DIER_UIE;
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 0u, 0u);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
    running = true;
    late_timer_fed();
}

void late_timer_fed(void)
{
    if(!running)
    {
        return;
    }
    TIM6->CNT = 0u;
    TIM6->CR1 |= TIM_CR1_CEN;
    if(noted)
    {
        noted = false;
        late_timer_save(NULL, NULL);
    }
}

__attribute__((used)) void late_timer_hit(uintptr_t msp, uint32_t exc_return)
{
    TIM6->SR = 0u;
    const uintptr_t frame = ((exc_return & 4u) != 0u) ? (uintptr_t)__get_PSP() : msp;
    TaskHandle_t task = late_timer_suspect();
    TaskHandle_t current = xTaskGetCurrentTaskHandle();
    late_place_t place;
    if((task == NULL) || (task == current))
    {
        task = current;
        if(!late_timer_frame(frame, exc_return, &place)) return;
    }
    else if(!late_timer_waiting(task, &place))
    {
        return;
    }
    late_timer_save(&place, task);
    noted = true;
}

#if defined(__arm__)
__attribute__((naked)) void TIM6_DAC_IRQHandler(void)
{
    __asm volatile("mrs r0, msp\n mov r1, lr\n b late_timer_hit\n");
}
#endif
