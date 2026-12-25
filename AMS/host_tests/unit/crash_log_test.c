/*
 * crash_log_test.c
 * Author: Mahad Faisal* (2026)
 *
 * Crash records: reset after a panic, the log in flash through a power-off, and
 * the 0x6C5 frames.
 */
#include <assert.h>

#include "logic/faults/ams_safety.c"
#include "logic/faults/ams_fault_log.c"
#include "logic/faults/ams_watchdog.c"
#include "ams_safety_host.h"

app_data_t app;
static uint32_t tick;
uint32_t HAL_GetTick(void) { return tick; }
uint32_t osKernelGetTickCount(void) { return tick; }
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
    (void)port; (void)pin; (void)state;
}

/* The crash log's 64 KB. Power can fail after so many words. */
static uint8_t crash_flash_mem[CRASH_LOG_SIZE];
static uint32_t crash_flash_erases, crash_flash_words_left;
static const uint8_t *crash_mem_map(uint32_t a) { return &crash_flash_mem[a - CRASH_LOG_BASE]; }
static bool crash_mem_erase(uint32_t a, uint32_t n)
{
    assert(a == CRASH_LOG_BASE && n == CRASH_LOG_SIZE);
    memset(crash_flash_mem, 0xFF, sizeof(crash_flash_mem));
    crash_flash_erases++;
    return true;
}
static bool crash_mem_program(uint32_t a, const uint32_t *w, uint32_t n)
{
    assert(a >= CRASH_LOG_BASE && (a - CRASH_LOG_BASE) + (n * 4u) <= CRASH_LOG_SIZE);
    for(uint32_t i = 0u; i < n; i++)
    {
        uint32_t old;
        uint8_t *const p = &crash_flash_mem[(a - CRASH_LOG_BASE) + (i * 4u)];
        memcpy(&old, p, 4u);
        assert(old == UINT32_MAX);   /* never written twice */
        if(crash_flash_words_left == 0u) return false;
        crash_flash_words_left--;
        memcpy(p, &w[i], 4u);
    }
    return true;
}
static const crash_flash_t crash_mem = { crash_mem_map, crash_mem_erase, crash_mem_program };

static void next_start(uint32_t reset_csr)
{
    if((reset_csr & RCC_CSR_PORRSTF) != 0u)
    {
        /* Power was off: nothing in RAM survives. */
        ams_safety_host_reset_state();
        memset(&g_run_image, 0xA5, sizeof(g_run_image));
    }
    ams_safety_host_set_reset_csr(reset_csr);
    ams_safety_record_reset_cause();
    ams_safety_store_last_crash(&crash_mem);
}

static void test_crash_log(void)
{
    /* Reset at once, but the third crash within 60 s waits for the watchdog. */
    crash_times_t times = {0};
    assert(crash_may_reset(&times, 5000u));
    assert(crash_may_reset(&times, 20000u));
    assert(!crash_may_reset(&times, 30000u));
    assert(!crash_may_reset(&times, 20000u));
    assert(crash_may_reset(&times, 45000u));
    assert(crash_may_reset(&times, 59000u));
    assert(crash_may_reset(&times, 61000u));
    assert(crash_may_reset(&times, 1u));
    assert(!crash_may_reset(&times, 1u));
    times.age_ms[0] ^= 4u;      /* RAM did not survive */
    assert(crash_may_reset(&times, 1u));

    memset(crash_flash_mem, 0xFF, sizeof(crash_flash_mem));
    crash_flash_words_left = UINT32_MAX;
    crash_record_t r;

    next_start(RCC_CSR_PORRSTF);
    assert(ams_safety_last_crash() == NULL);
    assert(!crash_log_read(&crash_mem, 0u, &r));

    /* Crash, reset, power off, power on, read it back. */
    tick = 4321u;
    ams_safety_host_set_fault_regs(0x8200u, 1u, 0u, 0xDEAD0000u);
    ams_safety_panic(AMS_PANIC_BUSFAULT);
    assert(ams_safety_host_reset_count() == (AMS_VEHICLE_60S ? 1u : 0u));
    next_start(RCC_CSR_SFTRSTF);
    assert(ams_safety_last_crash() != NULL && ams_safety_last_crash()->sequence == 1u);
    next_start(RCC_CSR_SFTRSTF);    /* not saved twice */
    next_start(RCC_CSR_PORRSTF);
    assert(crash_log_read(&crash_mem, 0u, &r));
    assert(!crash_log_read(&crash_mem, 1u, &r));
    assert(ams_safety_last_crash() != NULL);
    r = *ams_safety_last_crash();
    assert(r.sequence == 1u && r.board == CRASH_BOARD_AMS && r.kind == CRASH_PANIC);
    assert(r.reason == AMS_PANIC_BUSFAULT && r.uptime_ms == 4321u && r.pc != 0u);
    assert(r.cfsr == 0x8200u && r.detail == 0xDEAD0000u && r.stuck_tasks == 0u);

    /* A watchdog reset with two stuck tasks. */
    ams_fault_log_event(AMS_FAULT_LOG_WATCHDOG_FEED_STOPPED, AMS_WATCHDOG_BLOCK_HEARTBEAT, 0x01u, 1u);
    ams_fault_log_event(AMS_FAULT_LOG_WATCHDOG_FEED_STOPPED, AMS_WATCHDOG_BLOCK_HEARTBEAT, 0x09u, 2u);
    next_start(RCC_CSR_IWDGRSTF);
    assert(ams_safety_last_crash()->kind == CRASH_WATCHDOG);
    assert(ams_safety_last_crash()->sequence == 2u);
    assert(ams_safety_last_crash()->stuck_tasks == 0x09u);
    assert(ams_safety_last_crash()->reason == AMS_WATCHDOG_BLOCK_HEARTBEAT);

    /* The ECU gets the same record from the CAN frames, in any order. */
    crash_record_t got = {0};
    uint8_t have = 0u;
    uint8_t d[8];
    static const uint8_t first[8] = { 0x20u, 0x01u, 0x01u, AMS_PANIC_BUSFAULT, 0u, 0u, 0u, 0u };
    crash_frame_encode(&r, 0u, 2u, d);
    assert(memcmp(d, first, 4u) == 0);
    r.sequence = 0x123456u;
    for(uint32_t i = 0u; i < CRASH_FRAME_PARTS; i++)
    {
        crash_frame_encode(&r, (uint8_t)((i * 3u) % CRASH_FRAME_PARTS), 1u, d);
        assert(crash_frame_decode(&got, &have, d) == (i == (CRASH_FRAME_PARTS - 1u)));
    }
    assert(got.sequence == r.sequence && got.pc == r.pc && got.lr == r.lr && got.cfsr == r.cfsr);
    assert(got.boot == r.boot && got.firmware_crc == r.firmware_crc && got.detail == r.detail);
    assert(got.reason == r.reason && got.kind == r.kind && got.uptime_ms == r.uptime_ms);

    /* Power fails while a record is written: the older ones stay readable. */
    crash_flash_words_left = 5u;
    ams_safety_panic(AMS_PANIC_NMI);
    next_start(RCC_CSR_SFTRSTF);
    assert(crash_log_read(&crash_mem, 0u, &r) && r.sequence == 2u);
    crash_flash_words_left = UINT32_MAX;
    ams_safety_panic(AMS_PANIC_HARDFAULT);
    next_start(RCC_CSR_SFTRSTF);
    assert(crash_log_read(&crash_mem, 0u, &r) && r.sequence == 3u && r.reason == AMS_PANIC_HARDFAULT);

    /* 1024 places, the last one is for calls: full only then, erased once, numbers go on. */
    for(uint32_t i = 0u; i < 1019u; i++)
    {
        ams_safety_panic(AMS_PANIC_HARDFAULT);
        next_start(RCC_CSR_SFTRSTF);
    }
    assert(crash_flash_erases == 0u);
    assert(crash_log_read(&crash_mem, 1021u, &r) && r.sequence == 1u);
    ams_safety_panic(AMS_PANIC_HARDFAULT);
    next_start(RCC_CSR_SFTRSTF);
    assert(crash_flash_erases == 1u);
    assert(crash_log_read(&crash_mem, 0u, &r) && r.sequence == 1023u);
    assert(!crash_log_read(&crash_mem, 1u, &r));

    /* The calls that led to a crash: saved with it, kept through a power-off, sent on CAN. */
    crash_calls_t calls, got_calls = {0};
    assert(ams_safety_last_calls() == NULL);
    ams_safety_panic(AMS_PANIC_BUSFAULT);
    g_calls = (crash_calls_t){ .count = 3u, .address = { 0x08020204u, 0x00000120u, 0x080FFFFEu } };
    crash_calls_seal(&g_calls, CRASH_BOARD_AMS, g_fault_log.boot_sequence);
    next_start(RCC_CSR_SFTRSTF);
    next_start(RCC_CSR_PORRSTF);
    assert(ams_safety_last_calls() != NULL && ams_safety_last_calls()->count == 3u);
    calls = *ams_safety_last_calls();
    assert(calls.sequence == 1024u && crash_log_read(&crash_mem, 0u, &r) && r.sequence == 1024u);
    for(uint32_t i = 0u; i < CRASH_CALLS_PARTS; i++)
    {
        crash_calls_encode(&calls, (uint8_t)((i * 3u) % CRASH_CALLS_PARTS), 1u, d);
        crash_calls_decode(&got_calls, d);
    }
    assert(got_calls.count == 3u && memcmp(got_calls.address, calls.address, sizeof(calls.address)) == 0);
    /* The next crash without calls does not show these. */
    ams_safety_panic(AMS_PANIC_BUSFAULT);
    next_start(RCC_CSR_SFTRSTF);
    assert(ams_safety_last_calls() == NULL);
    assert(crash_flash() == NULL);       /* no bootloader in this build */
}

int main(void)
{
    test_crash_log();
    puts("PASS crash log: reset after a panic, power-off, power failure while writing, CAN frames");
    return 0;
}
