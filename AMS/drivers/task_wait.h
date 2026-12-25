/*
 * task_wait.h - the wait between two cycles of a task, and how many came late.
 * IDENTICAL COPY in DER26-AMS and DER26-ECU. Author: Mahad Faisal* (2026)
 */
#ifndef TASK_WAIT_H
#define TASK_WAIT_H
#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

typedef struct
{
    uint32_t late;          /* cycles that took longer than the period */
    uint32_t skipped;       /* periods without a cycle because of that */
    uint32_t longest_job;   /* most processor time of one cycle, in clock cycles */
} task_wait_t;

/* At the end of a cycle: waits for the next multiple of `period` ticks after *last,
 * which starts as xTaskGetTickCount() before the loop. Always waits at least one tick.
 * Returns xTaskPeriodicDelay(): 1 on time, N if N - 1 periods were skipped, 0 early or
 * the first time. */
TickType_t task_wait_next(TickType_t *last, TickType_t period);
/* The same count for a task that waits in its own way: call it once per cycle. `period`
 * is the longest time between two calls that is on time, with one tick of slack. */
void task_wait_count(TickType_t *last, TickType_t period);
/* False: this task never called one of the two. */
bool task_wait_get(TaskHandle_t task, task_wait_t *out);

/* Each board has this one: processor time of the running task so far, wraps. */
uint32_t task_wait_job_cycles(void);
#endif
