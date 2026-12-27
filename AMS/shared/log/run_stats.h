/*
 * run_stats.h - processor time and math errors of each task, and CAN errors by type,
 * as frames for the log. IDENTICAL COPY in DER26-AMS and DER26-ECU.
 * Author: Mahad Faisal* (2026)
 *
 * The AMS sends them, the ECU writes its own into the raw log. Nothing acts on them.
 */
#ifndef RUN_STATS_H
#define RUN_STATS_H
#include <stdint.h>

typedef struct
{
    uint8_t task;           /* the board's own number */
    uint8_t fpu;            /* RUN_FPU_* of shared/diag/fpu_flags.h since the last frame of this task */
    uint16_t cpu_permille;  /* since the last frame of this task */
    uint16_t longest_10us;  /* longest time without a break, 0: not measured */
    uint16_t stack_free;    /* least ever, in words */
} run_task_t;

/* Counters that wrap. */
typedef struct
{
    uint32_t stuff, form, ack, bit, crc;
} can_errors_t;

/* From CAN_ESR.LEC: 1 stuff, 2 form, 3 ack, 4 and 5 bit, 6 crc. Others: none. */
void can_errors_note(can_errors_t *e, uint32_t lec);
void run_stats_task_encode(const run_task_t *t, uint8_t payload[8]);
/* The errors since `last`, at most 255 each, and the chip's two error counters. */
void can_errors_encode(const can_errors_t *now, const can_errors_t *last, uint8_t transmit,
                       uint8_t receive, uint8_t sequence, uint8_t payload[8]);

/* 0x6CA of the AMS, 0x6F4 in the ECU's raw log: waits, locks and queues, one page per
 * frame. Byte 0 the kind, byte 1 which one, then three numbers of 16 bits. */
typedef enum
{
    RTOS_TASK = 0,          /* late cycles, skipped cycles, most processor time of a cycle in 10 us */
    RTOS_INTERRUPTS,        /* load in 0.1 %, longest in 10 us, number per second */
    RTOS_LOCK,              /* longest wait in 10 us, rtos_pair(waited, held), rtos_pair(waits, time-outs) */
    RTOS_QUEUE,             /* most used, size, lost */
    RTOS_INTERRUPTS_OFF     /* bench only: longest in us, code address (high, low) */
} rtos_page_t;
typedef struct
{
    uint32_t most, size, lost;
} rtos_queue_t;
#define RTOS_NOBODY 0xFFu   /* a task without a number here */
void rtos_page_encode(rtos_page_t kind, uint8_t which, uint32_t a, uint32_t b, uint32_t c,
                      uint8_t payload[8]);
/* Two numbers of 8 bits, at most 255 each. */
uint32_t rtos_pair(uint32_t high, uint32_t low);
#endif
