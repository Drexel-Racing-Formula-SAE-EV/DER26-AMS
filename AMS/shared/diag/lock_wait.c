/* lock_wait.c - see lock_wait.h. IDENTICAL COPY in DER26-AMS and DER26-ECU.
 * Author: Mahad Faisal* (2026) */
#include "shared/diag/lock_wait.h"

#include "main.h"

osStatus_t lock_wait_acquire(lock_wait_t *lock, osMutexId_t mutex, uint32_t timeout)
{
    osStatus_t status = osMutexAcquire(mutex, 0u);
    if((status != osErrorResource) || (xTaskGetSchedulerState() != taskSCHEDULER_RUNNING))
    {
        return ((status == osErrorResource) && (timeout != 0u)) ? osMutexAcquire(mutex, timeout) : status;
    }
    uint32_t waited = 0u;
    TaskHandle_t held = NULL;
    if(timeout != 0u)
    {
        held = (TaskHandle_t)osMutexGetOwner(mutex);
        const uint32_t start = DWT->CYCCNT;
        status = osMutexAcquire(mutex, timeout);
        waited = DWT->CYCCNT - start;
    }
    taskENTER_CRITICAL();   /* a task that timed out does not have the mutex */
    lock->waits++;
    if((timeout != 0u) && (status != osOK)) lock->timeouts++;
    if(waited > lock->longest)
    {
        lock->longest = waited;
        lock->waited = xTaskGetCurrentTaskHandle();
        lock->held = held;
    }
    taskEXIT_CRITICAL();
    return status;
}

lock_wait_t lock_wait_read(const lock_wait_t *lock)
{
    taskENTER_CRITICAL();
    const lock_wait_t copy = *lock;
    taskEXIT_CRITICAL();
    return copy;
}
