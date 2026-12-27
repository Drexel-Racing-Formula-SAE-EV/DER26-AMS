/* Forced into every file: Cortex instructions become nothing, the microsecond
 * timer reads simulated time. Peripheral registers are plain mapped memory.
 * Author: Mahad Faisal* (2026) */
#ifndef RIG_PRE_H
#define RIG_PRE_H
__asm__(".macro dmb x\n.endm\n.macro dsb x\n.endm\n.macro isb x\n.endm\n.macro cpsid x\n.endm\n.macro cpsie x\n.endm\n.macro wfi\n.endm\n"
        ".macro mrs r, s\nmov $0, \\r\n.endm\n.macro msr s, r\n.endm\n");
#include "stm32f7xx_hal.h"
uint32_t rig_us(TIM_HandleTypeDef *h);
void rig_us_set(TIM_HandleTypeDef *h, uint32_t v);
#undef NVIC_SystemReset
void rig_reset(void);
#define NVIC_SystemReset rig_reset
/* Write-one-to-clear flags. */
#undef __HAL_CAN_CLEAR_FLAG
#define __HAL_CAN_CLEAR_FLAG(h, f) ((h)->Instance->MSR &= ~CAN_MSR_ERRI)
#undef __HAL_TIM_GET_COUNTER
#undef __HAL_TIM_SET_COUNTER
#define __HAL_TIM_GET_COUNTER(h) rig_us(h)
#define __HAL_TIM_SET_COUNTER(h, v) rig_us_set(h, v)
#endif
