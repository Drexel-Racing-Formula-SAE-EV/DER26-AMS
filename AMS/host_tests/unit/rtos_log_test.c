/*
 * rtos_log_test.c - timeline, late cycles and mutex waits. IDENTICAL COPY in both repos.
 * Author: Mahad Faisal* (2026)
 *
 *   rtos_log_test FILE   also writes a timeline for the test of Tools/logs/timeline.py
 */
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* The kernel and the CPU, as far as the three files use them. */
typedef uint32_t TickType_t;
typedef void *TaskHandle_t;
typedef void *osMutexId_t;
typedef enum { osOK = 0, osErrorTimeout = -2, osErrorResource = -3 } osStatus_t;
static struct { uint32_t CYCCNT; } dwt;
static struct { uint32_t CCR; } scb;
#define DWT (&dwt)
#define SCB (&scb)
#define SCB_CCR_DC_Msk 1u
#define SCB_CleanDCache_by_Addr(a, n) ((void)(a), (void)(n))
#define __DSB() ((void)0)
#define __DMB() ((void)0)
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
#define taskSCHEDULER_RUNNING 2
static uint32_t SystemCoreClock = 216000000u, ipsr, ticks;
static uint32_t __get_IPSR(void) { return ipsr; }
static uint32_t HAL_GetTick(void) { return ticks; }
static TaskHandle_t current;
static TaskHandle_t xTaskGetCurrentTaskHandle(void) { return current; }
static int xTaskGetSchedulerState(void) { return taskSCHEDULER_RUNNING; }
static TickType_t xTaskGetTickCount(void) { return ticks; }
/* FreeRTOS 11.3.1. */
static TickType_t xTaskPeriodicDelay(TickType_t *last, TickType_t period)
{
    const TickType_t gone = ticks - *last, periods = gone / period;
    *last += periods * period;
    ticks += period - (gone - (periods * period));
    return periods;
}
typedef long BaseType_t;
#define pdTRUE 1
#define pdFALSE 0
static uint32_t wakes, yields;
static uint32_t ulTaskNotifyTake(BaseType_t clear, TickType_t longest)
{
    assert(clear == pdTRUE);
    const uint32_t count = wakes;
    if(count == 0u) ticks += longest;
    wakes = 0u;
    return count;
}
static void vTaskNotifyGiveFromISR(TaskHandle_t task, BaseType_t *woken)
{ assert(task != NULL); *woken = (wakes++ == 0u) ? pdTRUE : pdFALSE; }
#define portYIELD() ((void)yields++)
static osStatus_t reply[2];
static uint32_t asked[2];
static unsigned asks;
static osStatus_t osMutexAcquire(osMutexId_t mutex, uint32_t timeout)
{
    (void)mutex;
    asked[asks] = timeout;
    if(asks == 1u) dwt.CYCCNT += 5000u;
    return reply[asks++];
}
static TaskHandle_t osMutexGetOwner(osMutexId_t mutex) { (void)mutex; return (TaskHandle_t)0x30; }

#include "../../drivers/timeline.c"
#undef TASKS
#include "../../drivers/task_wait.c"
#include "../../drivers/lock_wait.c"

static uint32_t cpu;
uint32_t task_wait_job_cycles(void) { return cpu; }

static void at(uint32_t cycles, uint32_t what, uint32_t who, uint32_t more)
{
    dwt.CYCCNT = cycles;
    timeline_add(what, who, more);
}

static void test_timeline(const char *path)
{
    memset(ring, 0xA5, sizeof(ring));       /* power-on */
    timeline_init(2u, 0x12345678u, false);
    assert(timeline_frozen() == NULL && live == &ring[0]);
    assert(timeline_task("apps") == 0u && timeline_task("SD logger") == 1u);
    assert(timeline_task("apps") == 0u);    /* the same after a restart of the task */

    /* the clock wraps in the middle */
    at(0xFFFFF000u, TIMELINE_TASK_IN, 1u, 0u);
    at(0xFFFFF100u, TIMELINE_TASK_READY, 0u, 0u);
    at(0xFFFFF200u, TIMELINE_TASK_IN, 0u, 0u);
    ipsr = 36u; dwt.CYCCNT = 0xFFFFFF00u;
    timeline_irq_enter();
    dwt.CYCCNT += 100u; ipsr = 70u;
    timeline_irq_enter();                   /* a higher one breaks in */
    dwt.CYCCNT += 100u;
    timeline_irq_exit();
    ipsr = 36u; dwt.CYCCNT += 100u;
    timeline_irq_exit();
    assert(irq.count == 1u && irq.cycles == 300u && irq.longest == 300u);
    at(0x200u, TIMELINE_MARK, 1u, 1u);
    at(0x1000u, TIMELINE_TASK_IN, 1u, 0u);
    ticks = 5000u; dwt.CYCCNT = 0x2000u;
    assert(timeline_freeze(TIMELINE_EVENT, 1u));
    const timeline_t *t = timeline_frozen();
    assert(t == &ring[0] && live == &ring[1] && t->next == 9u && t->who == 1u && t->uptime_ms == 5000u);
    if(path != NULL)
    {
        FILE *f = fopen(path, "wb");
        assert(f != NULL && fwrite(t, sizeof(*t), 1u, f) == 1u);
        fclose(f);
    }
    /* a second event waits, a crash does not */
    at(0x2100u, TIMELINE_TASK_IN, 0u, 0u);
    assert(!timeline_freeze(TIMELINE_EVENT, 2u) && live == &ring[1]);
    assert(timeline_freeze(TIMELINE_CRASH, 3u) && live == NULL);
    timeline_add(TIMELINE_TASK_IN, 0u, 0u); /* nothing to write to */
    /* both are there after the reset, and the RAM of one is used again once it is saved */
    timeline_init(2u, 0x12345678u, false);
    assert(timeline_frozen() == &ring[0] && live == NULL);
    timeline_release();
    assert(timeline_frozen() == &ring[1] && timeline_frozen()->reason == TIMELINE_CRASH && live == &ring[0]);
    timeline_release();
    assert(timeline_frozen() == NULL && live == &ring[0]);

    /* a watchdog reset without a word; after any other reset it is not kept */
    for(uint32_t i = 0u; i < 5000u; i++) at(i * 10u, TIMELINE_TASK_IN, 1u, 0u);
    timeline_init(2u, 1u, true);
    assert(timeline_frozen() == &ring[0] && ring[0].reason == TIMELINE_RESET && ring[0].cycles == 49990u);
    assert(strcmp(ring[0].name[1], "SD logger") == 0);
    timeline_release();
    at(1u, TIMELINE_TASK_IN, 1u, 0u);
    timeline_init(2u, 1u, false);
    assert(timeline_frozen() == NULL);
    /* another board's or older format */
    ring[0].state = TIMELINE_STATE_FROZEN; ring[0].next = 4u; ring[0].version = 9u;
    timeline_init(2u, 1u, false);
    assert(timeline_frozen() == NULL);
}

static void test_wait(void)
{
    task_wait_t w;
    TickType_t last = ticks = 1000u;
    const TickType_t work[] = {3u, 9u, 10u, 4u, 27u, 0u};
    const TickType_t want[] = {0u, 1u, 2u, 1u, 3u, 1u};
    current = (TaskHandle_t)0x10;
    assert(!task_wait_get(current, &w));
    for(uint32_t i = 0u; i < 6u; i++)
    {
        ticks += work[i];
        cpu += work[i] * 1000u;
        const TickType_t before = ticks;
        assert(task_wait_next(&last, 10u) == want[i]);
        assert(ticks > before && (ticks % 10u) == 0u);  /* sleeps every time, keeps the grid */
    }
    assert(task_wait_get(current, &w) && w.late == 2u && w.skipped == 3u && w.longest_job == 27000u);

    /* own way of waiting: one tick of slack, and another line */
    current = (TaskHandle_t)0x20;
    TickType_t counted = ticks;
    const TickType_t gap[] = {10u, 11u, 12u, 3u, 40u};
    for(uint32_t i = 0u; i < 5u; i++) { ticks += gap[i]; task_wait_count(&counted, 10u); }
    assert(task_wait_get(current, &w) && w.late == 2u && w.skipped == 4u);
    assert(task_wait_get((TaskHandle_t)0x10, &w) && w.late == 2u);
    /* sleeps until it is woken: a wake before the wait counts, two are one */
    current = (TaskHandle_t)0x30;
    task_wake_isr(NULL);
    assert(wakes == 0u && yields == 0u);
    TickType_t since = ticks;
    assert(!task_wait_wake(50u) && ticks == since + 50u);
    task_wake_isr(current); task_wake_isr(current);
    assert(yields == 1u);
    since = ticks; cpu += 7000u;
    assert(task_wait_wake(50u) && ticks == since);
    assert(!task_wait_wake(50u) && ticks == since + 50u);
    assert(task_wait_get(current, &w) && w.late == 0u && w.longest_job == 7000u);
    /* more tasks than lines: they still wait */
    for(uintptr_t i = 1u; i < 40u; i++)
    {
        current = (TaskHandle_t)(i * 0x100u); last = ticks; const TickType_t before = ticks;
        (void)task_wait_next(&last, 10u); assert(ticks == before + 10u);
    }
}

static osStatus_t take(lock_wait_t *l, osStatus_t first, osStatus_t second, uint32_t timeout)
{
    asks = 0u; reply[0] = first; reply[1] = second;
    return lock_wait_acquire(l, (osMutexId_t)0x99, timeout);
}

static void test_lock(void)
{
    lock_wait_t l = {0};
    current = (TaskHandle_t)0x40;
    assert(take(&l, osOK, osOK, 10u) == osOK && asks == 1u && asked[0] == 0u && l.waits == 0u);
    assert(take(&l, osErrorResource, osOK, 10u) == osOK && asks == 2u && asked[1] == 10u);
    assert(l.waits == 1u && l.timeouts == 0u && l.longest == 5000u);
    assert(l.waited == (TaskHandle_t)0x40 && l.held == (TaskHandle_t)0x30);
    assert(take(&l, osErrorResource, osErrorTimeout, 7u) == osErrorTimeout && l.waits == 2u && l.timeouts == 1u);
    /* no wait asked for: the same answer as before, only counted */
    assert(take(&l, osErrorResource, osOK, 0u) == osErrorResource && asks == 1u && l.waits == 3u && l.timeouts == 1u);
}

int main(int argc, char **argv)
{
    test_timeline((argc > 1) ? argv[1] : NULL);
    test_wait();
    test_lock();
    puts("PASS timeline through a reset, late cycles, mutex waits");
    return 0;
}
