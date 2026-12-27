/*
 * rtos_log_kernel_test.c - the timing log on the real kernel, with the FreeRTOSConfig.h of
 * the board. IDENTICAL COPY in both repos. Author: Mahad Faisal* (2026)
 */
#include <string.h>

#include "kernel_test.h"

#include "cmsis_os2.h"
#include "shared/diag/interrupts_off.h"
#include "shared/diag/late_timer.h"
#include "shared/diag/lock_wait.h"
#include "shared/diag/task_wait.h"
#include "shared/diag/timeline.h"
#include "queue.h"
#include "semphr.h"

#define STACK 512u
#define TASK(name) static StaticTask_t name##_tcb; static StackType_t name##_stack[STACK]; static TaskHandle_t name
TASK(steady); TASK(slow); TASK(owner); TASK(waiter); TASK(sleeper); TASK(judge);
#define START(name, priority) name = xTaskCreateStatic(name##_fn, #name, STACK, NULL, (priority), name##_stack, &name##_tcb)

/* The first and the last line of every interrupt handler of the board. */
#if defined(KERNEL_TEST_AMS)
#include "app/diagnostics/ams_perf.h"
#define IRQ_ENTER() ams_perf_irq_enter()
#define IRQ_EXIT() ams_perf_irq_exit()
#else
#define IRQ_ENTER() timeline_irq_enter()
#define IRQ_EXIT() timeline_irq_exit()
#endif
TaskHandle_t late_timer_suspect(void) { return NULL; }
void late_timer_save(const late_place_t *place, TaskHandle_t task) { (void)place; (void)task; }

/* ---------------------------------------------- late cycles */
static volatile uint32_t steady_cycles, steady_off_grid;
static void steady_fn(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    const TickType_t start = last;
    for(;;)
    {
        (void)task_wait_next(&last, 10u);
        steady_cycles++;
        if(((xTaskGetTickCount() - start) % 10u) != 0u) steady_off_grid++;
    }
}
static volatile TickType_t slow_returned[4];
static void slow_fn(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    const TickType_t start = last;
    for(uint32_t i = 0u; i < 4u; i++)
    {
        /* cycle 2 takes 25 ms of a 10 ms period */
        if(i == 2u) while((xTaskGetTickCount() - start) < 45u) {}
        slow_returned[i] = task_wait_next(&last, 10u);
        CHECK(((xTaskGetTickCount() - start) % 10u) == 0u);
    }
    vTaskSuspend(NULL);
}

/* ---------------------------------------------- mutexes */
static StaticSemaphore_t mutex_memory, recursive_memory;
static osMutexId_t mutex, recursive;
static lock_wait_t mutex_wait, recursive_wait;
static void owner_fn(void *arg)
{
    (void)arg;
    vTaskDelay(60u);                /* the slow task is done */
    CHECK(lock_wait_acquire(&mutex_wait, mutex, 10u) == osOK);
    CHECK(lock_wait_acquire(&recursive_wait, recursive, 10u) == osOK);
    CHECK(lock_wait_acquire(&recursive_wait, recursive, 0u) == osOK);     /* its own again */
    xTaskNotifyGive(waiter);
    const TickType_t start = xTaskGetTickCount();
    while((xTaskGetTickCount() - start) < 20u)
    {
        if((xTaskGetTickCount() - start) == 15u) CHECK(uxTaskPriorityGet(NULL) == uxTaskPriorityGet(waiter));
    }
    CHECK(osMutexRelease(mutex) == osOK);
    vTaskDelay(20u);
    CHECK(osMutexRelease(recursive) == osOK && osMutexRelease(recursive) == osOK);
    vTaskSuspend(NULL);
}
static void waiter_fn(void *arg)
{
    (void)arg;
    CHECK(ulTaskNotifyTake(pdFALSE, portMAX_DELAY) == 1u);
    CHECK(lock_wait_acquire(&mutex_wait, mutex, 0u) == osErrorResource);
    CHECK(lock_wait_acquire(&mutex_wait, mutex, 5u) == osErrorTimeout);
    CHECK(lock_wait_acquire(&mutex_wait, mutex, 100u) == osOK);
    CHECK(osMutexRelease(mutex) == osOK);
    CHECK(lock_wait_acquire(&recursive_wait, recursive, 100u) == osOK);
    CHECK(osMutexRelease(recursive) == osOK);
    (void)xSemaphoreTake((SemaphoreHandle_t)mutex, portMAX_DELAY);
    (void)xSemaphoreTake((SemaphoreHandle_t)mutex, portMAX_DELAY);        /* for good: see judge_fn() */
}

/* ---------------------------------------------- interrupts and notification slots */
static volatile uint32_t low_runs, high_runs;
void test_irq_high(void) { IRQ_ENTER(); high_runs++; portYIELD_FROM_ISR(pdFALSE); }
void test_irq_low(void)
{
    IRQ_ENTER();
    low_runs++;
    if((low_runs % 2u) == 0u)                       /* the way of task_wait.h */
    {
        task_wake_isr(NULL);                        /* a task that has not started */
        task_wake_isr(sleeper);
        NVIC_SetPendingIRQ((IRQn_Type)31);
        __DSB(); __ISB();
        IRQ_EXIT();
        return;
    }
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(sleeper, &woken);
    NVIC_SetPendingIRQ((IRQn_Type)31);              /* breaks in here */
    __DSB(); __ISB();
    portYIELD_FROM_ISR(woken);                      /* both ways: a task woken, or not */
}
static volatile uint32_t given;
static void sleeper_fn(void *arg)
{
    (void)arg;
    for(;;) given += ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
}

#if (defined(ECU_BENCH_INTERRUPTS_OFF) && ECU_BENCH_INTERRUPTS_OFF) || \
    (defined(AMS_BENCH_INTERRUPTS_OFF) && AMS_BENCH_INTERRUPTS_OFF)
static __attribute__((noinline)) void long_critical_section(void)
{
    taskENTER_CRITICAL();
    const uint32_t start = DWT->CYCCNT;
    while((DWT->CYCCNT - start) < 25000u) {}        /* 1 ms */
    taskEXIT_CRITICAL();
}
#endif

/* ---------------------------------------------- the checks */
static bool inside(uint32_t address, const void *object, size_t size)
{
    return (address >= (uint32_t)object) && (address < ((uint32_t)object + size));
}

static void judge_fn(void *arg)
{
    (void)arg;
    vTaskDelay(150u);
    task_wait_t w;
    CHECK(slow_returned[0] == 0u && slow_returned[1] == 1u && slow_returned[2] == 3u && slow_returned[3] == 1u);
    CHECK(task_wait_get(slow, &w) && w.late == 1u && w.skipped == 2u);
    CHECK(task_wait_get(steady, &w) && w.late == 0u && steady_off_grid == 0u && steady_cycles >= 9u);
    print("PASS late cycles are counted and the period stays\n");

    CHECK(mutex_wait.waits == 3u && mutex_wait.timeouts == 1u);
    CHECK(mutex_wait.waited == waiter && mutex_wait.held == owner);
    CHECK(mutex_wait.longest > (12u * 25000u) && mutex_wait.longest < (17u * 25000u));
    CHECK(recursive_wait.waits == 1u && recursive_wait.waited == waiter && recursive_wait.held == owner);
    CHECK(uxTaskPriorityGet(owner) == 5u);
    print("PASS mutex waits: who, for whom, how long, time-outs\n");

    /* What a task waits for, out of the kernel's own lists. */
    CHECK(inside(late_timer_waits_for(waiter), &mutex_memory, sizeof(mutex_memory)));
    const uint32_t asleep = late_timer_waits_for(sleeper), delayed = late_timer_waits_for(steady);
    CHECK(asleep != 0u && delayed != 0u && asleep != delayed);
    CHECK(eTaskGetState(sleeper) == eBlocked);
    late_place_t place;
    CHECK(late_timer_waiting(waiter, &place) && place.sp > (uint32_t)waiter_stack &&
          place.sp <= (uint32_t)&waiter_stack[STACK] && place.pc < 0x00400000u);
    print("PASS what a stuck task waited for\n");

    const timeline_irq_t before = timeline_irq_time();
    for(uint32_t i = 0u; i < 50u; i++)
    {
        NVIC_SetPendingIRQ((IRQn_Type)30);
        __DSB(); __ISB();
        if((i % 10u) == 0u) vTaskDelay(1u);
    }
    const timeline_irq_t after = timeline_irq_time();
    CHECK(low_runs == 50u && high_runs == 50u);
    CHECK((after.count - before.count) >= 50u && (after.count - before.count) < 70u);  /* and ticks */
    vTaskPrioritySet(NULL, 1u);     /* let the sleeper take the rest */
    CHECK(given == 50u);
    CHECK(configTASK_NOTIFICATION_ARRAY_ENTRIES == 1);

#if (defined(ECU_BENCH_INTERRUPTS_OFF) && ECU_BENCH_INTERRUPTS_OFF) || \
    (defined(AMS_BENCH_INTERRUPTS_OFF) && AMS_BENCH_INTERRUPTS_OFF)
    long_critical_section();
    uint32_t where;
    const uint32_t longest = interrupts_off_longest(&where);
    CHECK(longest >= 25000u && longest < 30000u);
    CHECK(where >= ((uint32_t)long_critical_section & ~1u) && where < (((uint32_t)long_critical_section & ~1u) + 32u));
    print("PASS the longest critical section and its place\n");
#endif

    CHECK(timeline_freeze(TIMELINE_EVENT, 1u));
    const timeline_t *const t = timeline_frozen();
    CHECK(t != NULL && t->next > 200u);
    int depth = 0;
    uint32_t enters = 0u, ready = 0u, in = 0u;
    const uint32_t first = (t->next > TIMELINE_ENTRIES) ? (t->next - TIMELINE_ENTRIES) : 0u;
    for(uint32_t i = first; i < t->next; i++)
    {
        const timeline_entry_t *const e = &t->entry[i % TIMELINE_ENTRIES];
        if(e->what == (uint8_t)TIMELINE_IRQ_IN) { depth++; enters++; CHECK(e->who == 15u || e->who == 46u || e->who == 47u); }
        if(e->what == (uint8_t)TIMELINE_IRQ_OUT) depth--;
        if(e->what == (uint8_t)TIMELINE_TASK_READY) ready++;
        if(e->what == (uint8_t)TIMELINE_TASK_IN) in++;
        CHECK(depth >= 0 && depth <= 2);
    }
    CHECK(depth == 0 && enters >= 100u && ready > 20u && in > 40u);
    print("PASS interrupts: every enter has its exit, also when one breaks in\n");
    CHECK(strcmp(t->name[uxTaskGetTaskNumber(judge)], "judge") == 0);
    save_file("kernel_timeline.bin", t, sizeof(*t));
    finish(0);
}

void run_tests(void)
{
#if defined(KERNEL_TEST_AMS)
    ams_perf_init();
#endif
    timeline_init(2u, 0xABCDu, false);
    static const osMutexAttr_t plain = {"plain", osMutexPrioInherit, &mutex_memory, sizeof(mutex_memory)};
    static const osMutexAttr_t twice = {"twice", osMutexPrioInherit | osMutexRecursive, &recursive_memory,
                                        sizeof(recursive_memory)};
    mutex = osMutexNew(&plain);
    recursive = osMutexNew(&twice);
    CHECK(mutex != NULL && recursive != NULL);
    NVIC_SetPriority((IRQn_Type)30, 6u);
    NVIC_SetPriority((IRQn_Type)31, 5u);
    NVIC_EnableIRQ((IRQn_Type)30);
    NVIC_EnableIRQ((IRQn_Type)31);
    START(steady, 9); START(slow, 8); START(owner, 5); START(waiter, 7); START(sleeper, 4); START(judge, 10);
}
