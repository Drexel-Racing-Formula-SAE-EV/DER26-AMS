/*
 * late_timer.h - looks where the program is shortly before the watchdog resets it.
 * IDENTICAL COPY in DER26-AMS and DER26-ECU. Author: Mahad Faisal* (2026)
 *
 * TIM6 restarts with every watchdog refresh. If the refreshes stop, its interrupt
 * comes at 60 % of the watchdog time (the watchdog's own clock may run 45 % fast)
 * and notes the place in the code. It feeds nothing, stops nothing and resets
 * nothing. Its priority is above the critical sections of FreeRTOS, so it also
 * sees a loop inside one. It does not run with all interrupts off.
 */
#ifndef LATE_TIMER_H
#define LATE_TIMER_H
#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

typedef struct
{
    uint32_t pc;
    uint32_t lr;
    uint32_t sp;             /* first word above the saved registers */
} late_place_t;

/* With the watchdog, and with every refresh. */
void late_timer_start(uint32_t watchdog_ms);
void late_timer_fed(void);

/* Each board has these two; both run in the interrupt. The first picks the task
 * that did not report, NULL: whatever was running. The second saves the place, or
 * drops it when it gets NULL because the refreshes went on. */
TaskHandle_t late_timer_suspect(void);
void late_timer_save(const late_place_t *place, TaskHandle_t task);

/* Registers the CPU pushed at `frame`. False: not in RAM. */
bool late_timer_frame(uintptr_t frame, uint32_t exc_return, late_place_t *out);
/* A task that is not running, from what the scheduler saved. */
bool late_timer_waiting(TaskHandle_t task, late_place_t *out);
/* The list the scheduler has the task in, 0: not in RAM. Look it up in the .elf: inside
 * a queue or mutex: waits for that. xDelayedTaskList1/2: sleeps. xSuspendedTaskList:
 * waits for a notification. pxReadyTasksLists: runs, or could run. */
uint32_t late_timer_waits_for(TaskHandle_t task);
#endif
