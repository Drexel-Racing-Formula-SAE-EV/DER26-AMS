/* boot_core.h - hardware-independent bootloader logic (host tested).
 * Author: Mahad Faisal* (2026) */
#ifndef BOOT_CORE_H
#define BOOT_CORE_H
#include "dfu_shared.h"

typedef struct
{
    /* Erase every sector touching [address, address + length). */
    bool (*erase)(uint32_t address, uint32_t length);
    bool (*program)(uint32_t address, const uint32_t *words, uint32_t count);
    const uint8_t *(*map)(uint32_t address);
    void (*reply)(const uint8_t data[8]);
} boot_io_t;

typedef struct
{
    const boot_io_t *io;
    uint16_t board;
    uint8_t reset_flags;
    uint32_t early_crashes;  /* in a row, this one included */
    uint32_t select_failures;
    bool session;            /* somebody is talking to us: do not start the app */
    bool run_requested;
    bool receiving;
    bool flags_known;
    uint8_t flags;
    uint32_t total_size;     /* header + payload */
    uint32_t payload_crc;
    uint32_t next_block;
    uint32_t frame_map;
    uint32_t block[DFU_BLOCK_SIZE / 4u];
    uint32_t header[DFU_HEADER_SIZE / 4u];
} boot_core_t;

void boot_core_init(boot_core_t *core, const boot_io_t *io, uint16_t board);
void boot_core_on_frame(boot_core_t *core, uint32_t id, const uint8_t data[8]);
/* Serial link: one WRITE command together with its whole block. */
void boot_core_on_write(boot_core_t *core, const uint8_t command[8], const uint8_t *block);
/* Repair an interrupted install; after a crash, count the attempt and
 * roll back an image that never became healthy, or a confirmed one that
 * crashed DFU_MAX_CRASHES times in a row right after its start.
 * Gives up after DFU_MAX_COPY_FAILURES until the next reset.
 * True when the application slot may be started. */
bool boot_core_select(boot_core_t *core, bool crashed);
bool boot_core_app_confirmed(const boot_core_t *core);
#endif
