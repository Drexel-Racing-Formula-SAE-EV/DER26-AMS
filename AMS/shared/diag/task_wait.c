/* task_wait.c - see task_wait.h. IDENTICAL COPY in DER26-AMS and DER26-ECU.
 * Author: Mahad Faisal* (2026) */
#include "shared/diag/task_wait.h"

#include <stddef.h>

#define TASKS 16u

/* A line is written only by its own task. */
static struct
{
    TaskHandle_t task;
    task_wait_t wait;
    uint32_t job_start;
    bool started;
} line[TASKS];

static uint32_t own_line(void)
{
    TaskHandle_t const task = xTaskGetCurrentTaskHandle();
    uint32_t i = 0u;
    while((i < TASKS) && (line[i].task != task))
    {
        TaskHandle_t nobody = NULL;
        if((line[i].task == NULL) &&
           __atomic_compare_exchange_n(&line[i].task, &nobody, task, false, __ATOMIC_RELAXED, __ATOMIC_RELAXED))
        {
            break;
        }
        if(line[i].task != task) i++;
    }
    return i;
}

static void job_ends(uint32_t i)
{
    if(i >= TASKS) return;
    const uint32_t now = task_wait_job_cycles();
    const uint32_t job = now - line[i].job_start;
    if(line[i].started && (job > line[i].wait.longest_job)) line[i].wait.longest_job = job;
    line[i].started = true;
    line[i].job_start = now;
}

static void count(uint32_t i, uint32_t periods)
{
    if((i >= TASKS) || (periods < 2u)) return;
    line[i].wait.late++;
    line[i].wait.skipped += periods - 1u;
}

TickType_t task_wait_next(TickType_t *last, TickType_t period)
{
    const uint32_t i = own_line();
    job_ends(i);
    const TickType_t periods = xTaskPeriodicDelay(last, period);
    count(i, periods);
    return periods;
}

void task_wait_count(TickType_t *last, TickType_t period)
{
    const uint32_t i = own_line();
    const TickType_t now = xTaskGetTickCount();
    job_ends(i);
    count(i, (now - *last + period - 2u) / period);   /* one tick of slack */
    *last = now;
}

bool task_wait_wake(TickType_t longest)
{
    job_ends(own_line());
    return ulTaskNotifyTake(pdTRUE, longest) != 0u;
}

void task_wake_isr(TaskHandle_t task)
{
    BaseType_t switch_now = pdFALSE;
    if(task == NULL) return;
    vTaskNotifyGiveFromISR(task, &switch_now);
    /* Not portYIELD_FROM_ISR(): that also reports the end of the interrupt, and the
     * interrupt handlers here do that themselves. */
    if(switch_now != pdFALSE) portYIELD();
}

bool task_wait_get(TaskHandle_t task, task_wait_t *out)
{
    for(uint32_t i = 0u; (i < TASKS) && (task != NULL); i++)
    {
        if(line[i].task == task)
        {
            *out = line[i].wait;
            return true;
        }
    }
    return false;
}
