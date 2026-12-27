/*
 * lock_wait.h - how long tasks wait for each mutex, and for whom.
 * IDENTICAL COPY in DER26-AMS and DER26-ECU. Author: Mahad Faisal* (2026)
 *
 * The same result and the same longest wait as osMutexAcquire() alone. Only a task that
 * finds the mutex taken spends extra time. Not from interrupts.
 */
#ifndef LOCK_WAIT_H
#define LOCK_WAIT_H
#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"

typedef struct
{
    uint32_t longest;       /* clock cycles */
    TaskHandle_t waited;    /* of the longest wait */
    TaskHandle_t held;      /* had the mutex when that wait began */
    uint32_t waits;         /* the mutex was taken; also counts takes without a wait */
    uint32_t timeouts;
} lock_wait_t;

osStatus_t lock_wait_acquire(lock_wait_t *lock, osMutexId_t mutex, uint32_t timeout);
lock_wait_t lock_wait_read(const lock_wait_t *lock);
#endif
