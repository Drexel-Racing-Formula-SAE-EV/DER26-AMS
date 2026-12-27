/* The chip header of the board, with a cycle counter that the emulator has.
 * Author: Mahad Faisal* (2026) */
#ifndef KERNEL_TEST_MAIN_H
#define KERNEL_TEST_MAIN_H
#include "stm32f7xx.h"
#ifdef KERNEL_TEST_BOARD_MAIN
#include_next <main.h>
#undef CAN1
#define CAN1 (&kernel_test_can1)
extern CAN_TypeDef kernel_test_can1;
#endif
#undef DWT
#define DWT (kernel_test_clock())
typedef struct { uint32_t CYCCNT, LAR, CTRL; } kernel_test_clock_t;
kernel_test_clock_t *kernel_test_clock(void);
uint32_t HAL_GetTick(void);
#endif
