/*
 * ams_safety_host.h
 * Author: Mahad Faisal* (2026)
 *
 * PC tests: set and read the state of ams_safety.c, ams_fault_log.c and
 * ams_watchdog.c. Include it after those files.
 */
#ifndef AMS_SAFETY_HOST_H
#define AMS_SAFETY_HOST_H

void ams_safety_host_reset_state(void)
{
    memset(&g_panic_record, 0, sizeof(g_panic_record));
    memset(&g_fault_log, 0, sizeof(g_fault_log));
    memset(&g_crash_times, 0, sizeof(g_crash_times));
    memset(&g_crash, 0, sizeof(g_crash));
    memset(&g_calls, 0, sizeof(g_calls));
    memset(&g_last_calls, 0, sizeof(g_last_calls));
    g_crash_new = false;
    g_host_reset_count = 0u;
    g_reset_flags = 0u;
    g_watchdog_hw_started = false;
    g_watchdog_runtime_enabled = false;
    g_watchdog_stop_feed_test = false;
    g_panic_active = false;
    g_host_reset_csr = 0u;
    g_host_cfsr = 0u;
    g_host_hfsr = 0u;
    g_host_mmfar = 0u;
    g_host_bfar = 0u;
    g_host_bms_forced_low = false;
    g_host_watchdog_start_fail = false;
}

void ams_safety_host_set_reset_csr(uint32_t csr)
{
    g_host_reset_csr = csr;
}

void ams_safety_host_set_fault_regs(uint32_t cfsr, uint32_t hfsr, uint32_t mmfar, uint32_t bfar)
{
    g_host_cfsr = cfsr;
    g_host_hfsr = hfsr;
    g_host_mmfar = mmfar;
    g_host_bfar = bfar;
}

uint32_t ams_safety_host_reset_count(void)
{
    return g_host_reset_count;
}

bool ams_safety_host_bms_forced_low(void)
{
    return g_host_bms_forced_low;
}

void ams_safety_host_fault_log_invalidate_entry(uint32_t index)
{
    if(index < AMS_FAULT_LOG_DEPTH)
    {
        g_fault_log.entry[index].commit = 0u;
    }
}

void ams_safety_host_fault_log_corrupt_entry_crc(uint32_t index)
{
    if(index < AMS_FAULT_LOG_DEPTH)
    {
        g_fault_log.entry[index].crc32 ^= 0x00000001u;
    }
}

void ams_safety_host_fault_log_corrupt_metadata(uint32_t write_index,
                                                uint32_t count,
                                                uint32_t next_sequence)
{
    g_fault_log.write_index = write_index;
    g_fault_log.count = count;
    g_fault_log.next_sequence = next_sequence;
}

#endif
