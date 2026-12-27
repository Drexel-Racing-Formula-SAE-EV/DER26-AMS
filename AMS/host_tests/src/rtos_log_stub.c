/* Host tests: no timeline, and the periodic wait as osDelay(). Author: Mahad Faisal* (2026) */
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"

#include "app/update/timeline_flash.h"
#include "shared/diag/lock_wait.h"
#include "shared/diag/task_wait.h"
#include "shared/diag/timeline.h"

__attribute__((weak)) TickType_t xTaskGetTickCount(void) { return osKernelGetTickCount(); }
TickType_t task_wait_next(TickType_t *last, TickType_t period)
{
    const TickType_t gone = osKernelGetTickCount() - *last, periods = gone / period;
    *last += periods * period;
    (void)osDelay(period - (gone - (periods * period)));
    return periods;
}
void task_wait_count(TickType_t *last, TickType_t period) { (void)last; (void)period; }
bool task_wait_wake(TickType_t longest) { (void)osDelay(longest); return false; }
void task_wake_isr(TaskHandle_t task) { (void)task; }
bool task_wait_get(TaskHandle_t task, task_wait_t *out) { (void)task; (void)out; return false; }
lock_wait_t lock_wait_read(const lock_wait_t *lock) { return *lock; }
void timeline_add(uint32_t what, uint32_t who, uint32_t more) { (void)what; (void)who; (void)more; }
timeline_irq_t timeline_irq_time(void) { return (timeline_irq_t){0}; }
bool timeline_freeze(timeline_reason_t reason, uint8_t who) { (void)reason; (void)who; return false; }
void timeline_flash_poll(bool bms_ok) { (void)bms_ok; }

/* Values for a laptop: rig/values_test.py tests the real one. */
#include "app/values_table.h"
der_values_t ams_values;
void ams_values_answer(canbus_device_t *canbus, uint32_t now_ms) { (void)canbus; (void)now_ms; }
/* The estimator, or the command line after a STOP. */
__attribute__((weak)) BaseType_t xTaskGenericNotify(TaskHandle_t task, UBaseType_t slot, uint32_t value, eNotifyAction action, uint32_t *was)
{ (void)task; (void)slot; (void)value; (void)action; (void)was; return pdPASS; }
