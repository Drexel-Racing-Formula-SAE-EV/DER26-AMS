/*
 * crash_log.h - crash records that survive a power-off.
 * Author: Mahad Faisal* (2026)
 * IDENTICAL COPY in DER26-AMS (AMS/logic/faults) and DER26-ECU
 * (ECU/logic/faults).
 *
 * The crash handler only writes RAM that survives a reset. The next start copies
 * the record to the flash between the update log and the application slot, before
 * the scheduler runs and with the outputs off. The log is append only and is
 * erased, at start-up only, when it is full. dfu_shared.h has the flash map.
 */
#ifndef CRASH_LOG_H
#define CRASH_LOG_H
#include <stdbool.h>
#include <stdint.h>

#define CRASH_LOG_BASE   0x08010000u
#define CRASH_LOG_SIZE   0x00010000u
#define CRASH_LOG_SHOWN  20u     /* newest records on the command line */

#define CRASH_BOARD_AMS  1u
#define CRASH_BOARD_ECU  2u

typedef enum
{
    CRASH_NONE = 0,
    CRASH_PANIC,        /* the crash handler ran; reason: the board's own number */
    CRASH_WATCHDOG,     /* reason: why the watchdog was not fed, 0 if not known */
    CRASH_CALLS         /* a crash_calls_t, not a crash */
} crash_kind_t;

typedef struct
{
    uint32_t sequence;      /* 1.. , set by crash_log_append() */
    uint8_t board;
    uint8_t kind;           /* crash_kind_t */
    uint8_t reason;
    uint8_t reset_flags;    /* RCC_CSR top byte seen by the next start */
    uint32_t boot;          /* number of the run that crashed */
    uint32_t uptime_ms;     /* of that run, 0 if not known */
    uint32_t pc;
    uint32_t lr;
    uint32_t cfsr;
    uint32_t hfsr;
    uint32_t stuck_tasks;   /* the board's heartbeat bits */
    uint32_t firmware_crc;  /* payload CRC of the image that crashed */
    uint32_t detail;        /* assert line, task number or fault address; watchdog: what the
                             * late task waited for, late_timer_waits_for() */
    char task[12];          /* running task, NUL padded, may be empty */
    uint32_t reserved;
    uint32_t crc;           /* CRC-32 of the 60 bytes above */
} crash_record_t;
_Static_assert(sizeof(crash_record_t) == 64u, "crash record layout");

/* The calls that led to a crash, saved right behind its record. */
#define CRASH_CALLS_MAX 13u
typedef struct
{
    uint32_t sequence;      /* of the crash; in RAM: number of the run */
    uint8_t board;
    uint8_t kind;           /* CRASH_CALLS */
    uint8_t count;
    uint8_t version;        /* 1 */
    uint32_t address[CRASH_CALLS_MAX]; /* return addresses, newest first */
    uint32_t crc;
} crash_calls_t;
_Static_assert(sizeof(crash_calls_t) == sizeof(crash_record_t), "crash calls layout");

typedef struct
{
    const uint8_t *(*map)(uint32_t address);
    bool (*erase)(uint32_t address, uint32_t length);
    bool (*program)(uint32_t address, const uint32_t *words, uint32_t count);
} crash_flash_t;

/* The board's flash. NULL in a build without the bootloader: there the program
 * itself fills this part of the flash. */
const crash_flash_t *crash_flash(void);
/* Payload CRC of the running image, 0 without the bootloader. */
uint32_t crash_image_crc(void);

/* Start-up only, outputs off. Sets sequence and crc of the record. */
bool crash_log_append(const crash_flash_t *flash, crash_record_t *record);
/* back = 0: the newest intact record. False: there is none. */
bool crash_log_read(const crash_flash_t *flash, uint32_t back, crash_record_t *out);

/* The board's fields and the CRC. False from the second: damaged or never written. */
void crash_calls_seal(crash_calls_t *calls, uint8_t board, uint32_t sequence);
bool crash_calls_valid(const crash_calls_t *calls);
/* Right after crash_log_append() of the same crash. */
bool crash_calls_append(const crash_flash_t *flash, const crash_calls_t *calls);
bool crash_calls_read(const crash_flash_t *flash, uint32_t sequence, crash_calls_t *out);

/* A crash resets the board at once. The third within this time waits for the
 * watchdog, so a crash at start-up cannot restart without a pause. Keep the
 * struct in RAM that survives a reset. */
#define CRASH_RESET_WINDOW_MS 60000u
typedef struct
{
    uint32_t magic;
    uint32_t age_ms[2];     /* of the last two crashes when this run started */
    uint32_t check;
} crash_times_t;
/* Call once per crash. True: reset now. */
bool crash_may_reset(crash_times_t *times, uint32_t uptime_ms);

/* The record as CAN frames: AMS to ECU, for the log. */
#define CRASH_FRAME_PARTS 7u
void crash_frame_encode(const crash_record_t *record, uint8_t part, uint8_t copy, uint8_t payload[8]);
/* Collects the parts of one record. True once all of them are there. */
bool crash_frame_decode(crash_record_t *record, uint8_t *have, const uint8_t payload[8]);
/* The calls, on the same ID with the next part numbers. Sent before the record. */
#define CRASH_CALLS_PARTS 7u
void crash_calls_encode(const crash_calls_t *calls, uint8_t part, uint8_t copy, uint8_t payload[8]);
void crash_calls_decode(crash_calls_t *calls, const uint8_t payload[8]);
#endif
