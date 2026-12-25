/*
 * rtos_diag_host.h
 * Author: Mahad Faisal* (2026)
 *
 * PC tests: includes ams_rtos_diag.c with a heap and stacks that the tests set.
 */
#ifndef RTOS_DIAG_HOST_H
#define RTOS_DIAG_HOST_H

#include "app/app.h"
#include "app/diagnostics/ams_rtos_diag.h"
#include "FreeRTOS.h"
#include "task.h"

static uint32_t g_host_heap_free = 8192u;
static uint32_t g_host_heap_min = 4096u;
static uint16_t g_host_stack_hw[AMS_RTOS_TASK_COUNT];

#undef taskDISABLE_INTERRUPTS
#undef uxTaskGetStackHighWaterMark
#define taskDISABLE_INTERRUPTS() ((void)0)
#define xPortGetFreeHeapSize() g_host_heap_free
#define xPortGetMinimumEverFreeHeapSize() g_host_heap_min
#define uxTaskGetStackHighWaterMark(handle) g_host_stack_hw[i]  /* task i of the loop */
#include "app/diagnostics/ams_rtos_diag.c"

void ams_rtos_host_set_heap(uint32_t free_bytes, uint32_t min_ever_free_bytes)
{
    g_host_heap_free = free_bytes;
    g_host_heap_min = min_ever_free_bytes;
}

void ams_rtos_host_set_stack_high_water(ams_rtos_task_id_t id, uint16_t words)
{
    if(id < AMS_RTOS_TASK_COUNT)
    {
        g_host_stack_hw[id] = words;
    }
}

void ams_rtos_host_reset_state(void)
{
    g_host_heap_free = 8192u;
    g_host_heap_min = 4096u;
    g_last_logged_stack_warn_mask = 0u;
    g_last_logged_heap_warn = false;
    for(uint8_t i = 0u; i < (uint8_t)AMS_RTOS_TASK_COUNT; i++)
    {
        g_host_stack_hw[i] = (uint16_t)(g_stack_words[i] / 2u);
    }
}

#endif
