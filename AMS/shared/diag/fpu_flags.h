/*
 * fpu_flags.h - which task calculated with something that is not a number, divided by
 * zero or got a number too large. IDENTICAL COPY in DER26-AMS and DER26-ECU.
 * Author: Mahad Faisal* (2026)
 *
 * The FPU keeps these flags for each task. The scheduler saves them with the task's
 * registers; fpu_flags_switch_out() reads and clears them there. For the log only.
 */
#ifndef FPU_FLAGS_H
#define FPU_FLAGS_H
#include <stdint.h>

/* A calculation gave no number, divided by zero, or was too large. */
#define RUN_FPU_INVALID  1u
#define RUN_FPU_DIVIDE   2u
#define RUN_FPU_OVERFLOW 4u

/* traceTASK_SWITCHED_OUT() of the scheduler. `top` is where it saved the registers. */
void fpu_flags_switch_out(const void *task, volatile uint32_t *top);
/* RUN_FPU_* of a task since the last call. */
uint8_t fpu_flags_take(const void *task);
#endif
