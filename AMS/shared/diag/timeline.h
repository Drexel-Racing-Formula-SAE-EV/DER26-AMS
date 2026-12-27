/*
 * timeline.h - what ran when: the last 2,048 task switches and interrupts.
 * IDENTICAL COPY in DER26-AMS and DER26-ECU. Author: Mahad Faisal* (2026)
 *
 * The scheduler's trace hooks and the interrupt handlers write 8 bytes each into RAM
 * that a reset does not clear. timeline_freeze() keeps what is there and recording goes
 * on in a second ring, so it costs no time to copy. ECU: saved to TLsss_nn.BIN on the
 * SD card. AMS: saved to the flash. Tools/logs/timeline.py of the ECU shows a file.
 */
#ifndef TIMELINE_H
#define TIMELINE_H
#include <stdbool.h>
#include <stdint.h>

#define TIMELINE_ENTRIES  2048u     /* power of two */
#define TIMELINE_TASKS    16u
#define TIMELINE_NAME     12u

typedef enum
{
    TIMELINE_TASK_IN = 1,   /* who: task */
    TIMELINE_TASK_READY,    /* who: task */
    TIMELINE_IRQ_IN,        /* who: exception number, 15 is SysTick, 16 the first interrupt */
    TIMELINE_IRQ_OUT,
    TIMELINE_MARK           /* who: the board's event number, more: 1 start, 0 end */
} timeline_what_t;

/* Event numbers. ECU: event_id_t of ecu_event_log.c. */
#define TIMELINE_AMS_BMS_OK_LOW 1u

typedef enum
{
    TIMELINE_CRASH = 1,     /* handler of a fault, or an assert */
    TIMELINE_WATCHDOG,      /* late_timer.h: the watchdog was not fed */
    TIMELINE_RESET,         /* a watchdog reset without the two above */
    TIMELINE_EVENT          /* who: the board's event number */
} timeline_reason_t;

typedef struct
{
    uint32_t cycles;        /* processor clock, wraps */
    uint8_t what;
    uint8_t who;
    uint16_t more;
} timeline_entry_t;

typedef struct
{
    uint32_t state;         /* a TIMELINE_STATE_ word of timeline.c */
    uint32_t next;          /* entries written; the newest is at (next - 1) % 2048 */
    uint32_t cycles;        /* when it was frozen */
    uint32_t uptime_ms;
    uint32_t clock_hz;
    uint8_t board;          /* CRASH_BOARD_* */
    uint8_t version;        /* 1 */
    uint8_t reason;         /* timeline_reason_t */
    uint8_t who;
    uint32_t firmware_crc;
    uint32_t reserved;
    char name[TIMELINE_TASKS][TIMELINE_NAME];
    timeline_entry_t entry[TIMELINE_ENTRIES];
} timeline_t;
_Static_assert(sizeof(timeline_entry_t) == 8u, "timeline entry layout");
_Static_assert(sizeof(timeline_t) == (32u + 192u + 16384u), "timeline layout");

/* Before the scheduler. crashed: the last run ended with a watchdog reset. */
void timeline_init(uint8_t board, uint32_t firmware_crc, bool crashed);

/* Trace hooks of the scheduler. The number of a task, the same for the same name. */
uint32_t timeline_task(const char *name);
void timeline_add(uint32_t what, uint32_t who, uint32_t more);

/* First and last line of every interrupt handler. */
void timeline_irq_enter(void);
void timeline_irq_exit(void);
typedef struct
{
    uint32_t cycles;        /* in interrupts, wraps */
    uint32_t longest;       /* one interrupt and the ones that broke into it */
    uint32_t count;
} timeline_irq_t;
timeline_irq_t timeline_irq_time(void);

/* Task or interrupt. False: the last one is not saved yet, or nothing recorded. */
bool timeline_freeze(timeline_reason_t reason, uint8_t who);
/* A ring to save, NULL: none. timeline_release() once it is saved. */
const timeline_t *timeline_frozen(void);
void timeline_release(void);
#endif
