/*
 * interrupts_off.h - the longest critical section of FreeRTOS, and who started it.
 * IDENTICAL COPY in DER26-AMS and DER26-ECU. Author: Mahad Faisal* (2026)
 *
 * Bench only: ECU_BENCH_INTERRUPTS_OFF=1 or AMS_BENCH_INTERRUPTS_OFF=1. The build script
 * then lets the linker send vPortEnterCritical() and vPortExitCritical() through here.
 * Not seen: critical sections inside an interrupt, vTaskSuspendAll() and the few places
 * that use __disable_irq().
 */
#ifndef INTERRUPTS_OFF_H
#define INTERRUPTS_OFF_H
#include <stdint.h>

/* Clock cycles since the start; *where: the code address right after the entry. */
uint32_t interrupts_off_longest(uint32_t *where);
#endif
