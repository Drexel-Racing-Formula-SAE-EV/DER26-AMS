/*
 * call_stack.h - which functions called the one that stopped.
 * IDENTICAL COPY in DER26-AMS and DER26-ECU. Author: Mahad Faisal* (2026)
 *
 * Looks through a stack for return addresses with CmBacktrace. It cannot tell an
 * old return address that a function left on the stack from a live one, so there can
 * be an extra line in the list. Only for the crash handlers and late_timer.c.
 */
#ifndef CALL_STACK_H
#define CALL_STACK_H
#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

/* From `sp`, 0: from here, on the stack of `task`, or on the main stack if sp is not
 * on that one. NULL: main stack. Newest first; the rest is set to 0. Returns how many. */
uint8_t call_stack_read(TaskHandle_t task, uint32_t sp, uint32_t *out, uint8_t size);
#endif
