/*
 * dfu_shared.h - DER26 firmware update: image format, flash map, protocol.
 * IDENTICAL COPY in DER26-AMS (AMS/shared/boot) and DER26-ECU (ECU/shared/boot).
 *
 * Both boards (boundaries are sector boundaries in single and dual bank):
 *   0x08000000   32K  bootloader
 *   0x08008000   32K  update log (append only)
 *   0x08010000   64K  crash log (append only, written by the application at start-up)
 *   0x08020000  384K  application slot (512-byte header, then vector table)
 *   0x08080000  384K  backup slot (last confirmed application)
 *   0x08100000  384K  staging slot (image being received)
 * ECU only:
 *   0x08180000  384K  AMS image loaded by ST-LINK for `ams flash`
 * AMS only:
 *   0x08180000  256K  timelines, AMS/app/update/timeline_flash.h
 * Author: Mahad Faisal* (2026)
 */
#ifndef DFU_SHARED_H
#define DFU_SHARED_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define DFU_BOOT_BASE        0x08000000u
#define DFU_LOG_BASE         0x08008000u
#define DFU_LOG_SIZE         0x00008000u
#define DFU_APP_SLOT         0x08020000u
#define DFU_BACKUP_SLOT      0x08080000u
#define DFU_STAGING_SLOT     0x08100000u
#define DFU_SLOT_SIZE        0x00060000u
#define DFU_HEADER_SIZE      0x200u
#define DFU_APP_VECTORS      (DFU_APP_SLOT + DFU_HEADER_SIZE)
#define DFU_ECU_IMAGE_ADDR   0x08180000u

#define DFU_IMAGE_MAGIC      0x57465244u /* "DRFW" */
#define DFU_HEADER_VERSION   1u
#define DFU_BOOT_VERSION     4u
#define DFU_BOARD_ANY        0u /* serial link only: whoever is listening */
#define DFU_BOARD_AMS        1u
#define DFU_BOARD_ECU        2u

typedef struct
{
    uint32_t magic;          /* programmed last: a set magic = complete slot */
    uint16_t header_version;
    uint16_t board;
    uint32_t load_address;   /* DFU_APP_VECTORS */
    uint32_t payload_size;   /* multiple of 4 */
    uint32_t payload_crc;
    uint16_t series_cells;
    uint16_t build_profile;  /* | DFU_PROFILE_HEALTHY_MARK */
    char version[36];
    uint32_t header_crc;     /* CRC-32 of the 60 bytes above */
} dfu_header_t;
_Static_assert(sizeof(dfu_header_t) == 64u, "DFU header layout");

/* The application calls dfu_mark_healthy(). Without this bit a confirmed image
 * is never rolled back: its late crashes would look like early ones. */
#define DFU_PROFILE_HEALTHY_MARK 0x8000u

/* Write-once words in the header page, outside header_crc. */
#define DFU_CONFIRM_OFFSET   0x100u /* 0 = confirmed healthy */
#define DFU_ATTEMPT_OFFSET   0x104u
#define DFU_MAX_CRASHES      3u /* the third one rolls back */

/* Request left by the application for the bootloader (RAM survives reset). */
#define DFU_REQUEST_ADDR     0x2007FFE0u
#define DFU_REQUEST_MAGIC    0x21554644u
#define DFU_CLEAN_MAGIC      0x4E45434Cu /* a restart on purpose: not a crash */

/* Start record, same RAM: early crashes in a row, its complement, bootloader
 * version. Written by bootloader v4 and later before every start. */
#define DFU_START_ADDR       (DFU_REQUEST_ADDR + 8u)
#define DFU_RAN_HEALTHY      UINT32_MAX /* one more crash wraps to 0 */
#define DFU_EARLY_CRASH_MS   5000u
#define DFU_MAX_COPY_FAILURES 3u /* per reset, then wait for an update */

#define DFU_CAN_ID_CMD       0x7E0u /* ECU -> AMS */
#define DFU_CAN_ID_DATA      0x7E1u /* ECU -> AMS */
#define DFU_CAN_ID_REPLY     0x7E8u /* AMS -> ECU */
#define DFU_PROTO_VERSION    3u

#define DFU_FRAMES_PER_BLOCK 32u
#define DFU_BYTES_PER_FRAME  7u
#define DFU_BLOCK_SIZE       (DFU_FRAMES_PER_BLOCK * DFU_BYTES_PER_FRAME)

/* All commands are 8 bytes; replies are command | 0x80. Integers are LE. */
#define DFU_CMD_ENTER   0x01u /* 'D','F','U', board, 0, proto, 0 */
#define DFU_CMD_BEGIN   0x02u /* size[24], payload_crc[32] */
#define DFU_CMD_WRITE   0x03u /* block[16], rsvd, block_crc[32] */
#define DFU_CMD_END     0x04u
#define DFU_CMD_INSTALL 0x05u /* 0,0,0, payload_crc[32] */
#define DFU_CMD_RUN     0x06u
#define DFU_CMD_ROLLBACK 0x07u /* 0,0,0, payload_crc[32] of the backup to run */
#define DFU_CMD_INFO    0x08u /* index: 0 = board/version/last event, 1 = backup crc,
                               * 2 = series cells | profile << 16 of the installed image */
#define DFU_CMD_BAUD    0x0Au /* serial link only: 0,0,0, baud[32]; back to
                               * DFU_BAUD_DEFAULT after DFU_BAUD_IDLE_MS of silence */
#define DFU_BAUD_DEFAULT 115200u
#define DFU_BAUD_MAX     1000000u
#define DFU_BAUD_IDLE_MS 5000u
#define DFU_CMD_RESCUE  0x09u /* as ENTER; the application obeys in the interrupt */

#define DFU_STATUS_APP_VALID     0x01u
#define DFU_STATUS_APP_CONFIRMED 0x02u
#define DFU_STATUS_STAGING_VALID 0x04u
#define DFU_STATUS_BACKUP_VALID  0x08u

/* CAN contract between the two applications (DER26-CAN-V4). Change it together
 * with DER26_CAN_CONTRACT_NAME; `ams fw` warns when the boards disagree. */
#define DFU_CAN_CONTRACT    4u

/* Running-application side channel (standard CAN IDs, lowest priority). */
#define DFU_CAN_ID_CLI_IN   0x7E2u /* ECU -> AMS: b0 = last|line_id[2]|index[5], text[7] */
#define DFU_CAN_ID_FW       0x6F8u /* AMS -> ECU: boot ver | contract << 4, flags, events[16], app crc[32] */
#define DFU_CAN_ID_CLI_OUT  0x6F9u /* AMS -> ECU: sequence, text[7] (NUL padded) */
#define DFU_FW_CONFIRMED    0x01u
#define DFU_FW_BACKUP       0x02u
#define DFU_FW_CLI          0x04u
#define DFU_FW_CLI_FULL     0x08u /* bits 4-7: last dfu_event_t */

typedef enum
{
    DFU_EVENT_NONE = 0,
    DFU_EVENT_INSTALLED,       /* normal update */
    DFU_EVENT_ROLLED_BACK,     /* new image crashed DFU_MAX_CRASHES times */
    DFU_EVENT_USER_ROLLBACK,   /* requested */
    DFU_EVENT_FINISHED,        /* install completed after a power loss */
    DFU_EVENT_REPAIRED         /* damaged application replaced by the backup */
} dfu_event_t;

typedef struct
{
    uint32_t sequence;
    uint8_t event;
    uint8_t boot_version;
    uint8_t reset_flags;     /* RCC->CSR[31:24] seen by the bootloader */
    uint8_t reserved;
    uint32_t from_crc;       /* payload CRC before / after */
    uint32_t to_crc;
    char version[12];        /* start of the new image's version string */
    uint32_t crc;
} dfu_log_entry_t;
_Static_assert(sizeof(dfu_log_entry_t) == 32u, "DFU log layout");

typedef enum
{
    DFU_OK = 0,
    DFU_ERR_STATE,
    DFU_ERR_SIZE,
    DFU_ERR_SEQUENCE,
    DFU_ERR_MISSING,     /* reply carries the missing-frame bitmap */
    DFU_ERR_BLOCK_CRC,
    DFU_ERR_FLASH,
    DFU_ERR_HEADER,
    DFU_ERR_BOARD,
    DFU_ERR_IMAGE_CRC,
    /* sender side */
    DFU_ERR_NO_AMS,
    DFU_ERR_REFUSED,
    DFU_ERR_TIMEOUT,
    DFU_ERR_BUS,
    DFU_ERR_NO_BACKUP
} dfu_result_t;

/* Tell the bootloader that the coming reset is not a crash. Interrupts off. */
static inline void dfu_mark_clean_restart(void)
{
    volatile uint32_t *const request = (volatile uint32_t *)(uintptr_t)DFU_REQUEST_ADDR;
    request[0] = DFU_CLEAN_MAGIC;
    request[1] = ~DFU_CLEAN_MAGIC;
}

static inline bool dfu_start_valid(void)
{
    const volatile uint32_t *const start = (const volatile uint32_t *)(uintptr_t)DFU_START_ADDR;
    return start[1] == ~start[0];
}

/* The bootloader on this board, which may be older than this source. */
static inline uint32_t dfu_running_boot_version(void)
{
    return dfu_start_valid() ? ((const volatile uint32_t *)(uintptr_t)DFU_START_ADDR)[2] : 3u;
}

/* After DFU_EARLY_CRASH_MS. Clean the D-cache line afterwards. */
static inline void dfu_mark_healthy(void)
{
    volatile uint32_t *const start = (volatile uint32_t *)(uintptr_t)DFU_START_ADDR;
    if(dfu_start_valid())
    {
        start[0] = DFU_RAN_HEALTHY;
        start[1] = ~DFU_RAN_HEALTHY;
    }
}

uint32_t dfu_crc32(uint32_t crc, const void *data, size_t length);
uint32_t dfu_get32(const uint8_t *p);
void dfu_put32(uint8_t *p, uint32_t value);
/* Checks everything except the payload CRC. */
dfu_result_t dfu_header_check(const dfu_header_t *header, uint16_t board);
/* Full check of an image whose header sits at `slot`. */
dfu_result_t dfu_image_check(const uint8_t *slot, uint16_t board);
/* Newest intact log entry, or NULL. *blank gets the first free index. */
const dfu_log_entry_t *dfu_log_last(const uint8_t *log, uint32_t *blank);
const char *dfu_result_str(dfu_result_t result);
const char *dfu_event_str(uint32_t event);
#endif
