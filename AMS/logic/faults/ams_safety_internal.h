/* Private to logic/faults/: what ams_safety.c, ams_fault_log.c and ams_watchdog.c share. */
#ifndef AMS_SAFETY_INTERNAL_H_
#define AMS_SAFETY_INTERNAL_H_

#include "logic/faults/ams_safety.h"

#if defined(__GNUC__) && !defined(AMS_HOST_TEST)
#define AMS_NOINIT __attribute__((section(".noinit")))
#else
#define AMS_NOINIT
#endif

typedef uint32_t ams_irq_state_t;

/* ams_safety.c */
extern bool g_panic_active;
ams_irq_state_t ams_safety_irq_save(void);
void ams_safety_irq_restore(ams_irq_state_t state);
void ams_safety_zero_bytes(void *ptr, size_t len);
uint32_t ams_safety_now_tick(void);

/* ams_fault_log.c */
extern ams_fault_log_t g_fault_log;
void ams_fault_log_init_if_needed(void);
void ams_fault_log_begin_boot(void);
/* Why the watchdog was last left unfed in that boot. No entry: unchanged. */
void ams_fault_log_last_feed_stop(uint32_t boot_sequence, crash_record_t *out);
void ams_fault_log_event_raw_tick(uint32_t tick,
                                  ams_fault_log_event_t event,
                                  uint16_t reason,
                                  uint32_t arg0,
                                  uint32_t arg1);

/* ams_watchdog.c */
extern bool g_watchdog_hw_started;
extern bool g_watchdog_runtime_enabled;
extern bool g_watchdog_stop_feed_test;
#if AMS_HOST_TEST
extern bool g_host_watchdog_start_fail;
#endif

#endif /* AMS_SAFETY_INTERNAL_H_ */
