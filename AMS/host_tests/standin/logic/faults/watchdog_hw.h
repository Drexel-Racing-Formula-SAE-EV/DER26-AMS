/*
 * watchdog_hw.h
 * Author: Mahad Faisal* (2026)
 *
 * PC tests: stands in for logic/faults/watchdog_hw.h. The start works at once or not
 * at all, and feeds are only counted, in app_data_t.
 */
#ifndef WATCHDOG_HW_H
#define WATCHDOG_HW_H

#include "logic/faults/ams_safety_internal.h"

bool g_host_watchdog_start_fail;

static inline bool watchdog_hw_start_begun(void) { return false; }

static inline bool watchdog_start_hw(void)
{
    if(!AMS_ENABLE_IWDG) return false;
    g_watchdog_hw_started = g_watchdog_hw_started || !g_host_watchdog_start_fail;
    return g_watchdog_hw_started;
}

static inline void watchdog_feed_hw(void) { }

#endif
