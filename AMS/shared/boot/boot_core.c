/*
 * boot_core.c - bootloader logic shared by the AMS and the ECU.
 *
 * Power may fail at any point. Invariants:
 *  - a slot's magic word is programmed last and cleared before the slot is
 *    given up, so a set magic plus a good CRC means a complete image;
 *  - the application slot is erased only while staging or backup holds a
 *    complete image that boot_core_select() can install again.
 * Author: Mahad Faisal* (2026)
 */
#include "boot_core.h"
#include <string.h>

static const dfu_header_t *slot_header(const boot_core_t *c, uint32_t slot)
{
    return (const dfu_header_t *)(const void *)c->io->map(slot);
}

static bool slot_valid(const boot_core_t *c, uint32_t slot)
{
    return dfu_image_check(c->io->map(slot), c->board) == DFU_OK;
}

static uint32_t slot_word(const boot_core_t *c, uint32_t address)
{
    return dfu_get32(c->io->map(address));
}

static bool app_confirmed(const boot_core_t *c)
{
    return slot_word(c, DFU_APP_SLOT + DFU_CONFIRM_OFFSET) == 0u;
}

bool boot_core_app_confirmed(const boot_core_t *c)
{
    return app_confirmed(c);
}

static uint32_t slot_crc(const boot_core_t *c, uint32_t slot)
{
    return slot_header(c, slot)->payload_crc;
}

/* Best effort: a lost log entry must never block an update or a start. */
static void log_event(const boot_core_t *c, dfu_event_t event, uint32_t from_crc)
{
    dfu_log_entry_t entry = {0};
    uint32_t index;
    const dfu_log_entry_t *const last = dfu_log_last(c->io->map(DFU_LOG_BASE), &index);
    entry.sequence = (last != NULL) ? (last->sequence + 1u) : 1u;
    entry.event = (uint8_t)event;
    entry.boot_version = DFU_BOOT_VERSION;
    entry.reset_flags = c->reset_flags;
    entry.from_crc = from_crc;
    entry.to_crc = slot_crc(c, DFU_APP_SLOT);
    memcpy(entry.version, slot_header(c, DFU_APP_SLOT)->version, sizeof(entry.version));
    entry.crc = dfu_crc32(0u, &entry, offsetof(dfu_log_entry_t, crc));
    if(index >= (DFU_LOG_SIZE / sizeof(entry)))
    {
        if(!c->io->erase(DFU_LOG_BASE, DFU_LOG_SIZE))
        {
            return;
        }
        index = 0u;
    }
    (void)c->io->program(DFU_LOG_BASE + (index * sizeof(entry)),
                         (const uint32_t *)(const void *)&entry, sizeof(entry) / 4u);
}

static bool slot_retire(const boot_core_t *c, uint32_t slot)
{
    const uint32_t zero = 0u;
    if(slot_word(c, slot) != DFU_IMAGE_MAGIC)
    {
        return true;
    }
    return c->io->program(slot, &zero, 1u);
}

static bool slot_copy(const boot_core_t *c, uint32_t from, uint32_t to, bool confirmed)
{
    dfu_header_t header;
    const uint32_t zero = 0u;
    uint32_t words[64];

    memcpy(&header, c->io->map(from), sizeof(header));
    if(!slot_retire(c, to) ||
       !c->io->erase(to, DFU_HEADER_SIZE + header.payload_size))
    {
        return false;
    }
    for(uint32_t done = 0u; done < header.payload_size;)
    {
        uint32_t chunk = header.payload_size - done;
        if(chunk > sizeof(words))
        {
            chunk = sizeof(words);
        }
        memcpy(words, c->io->map(from + DFU_HEADER_SIZE + done), chunk);
        if(!c->io->program(to + DFU_HEADER_SIZE + done, words, chunk / 4u))
        {
            return false;
        }
        done += chunk;
    }
    if(confirmed && !c->io->program(to + DFU_CONFIRM_OFFSET, &zero, 1u))
    {
        return false;
    }
    memcpy(words, &header, sizeof(header));
    return c->io->program(to + 4u, &words[1], (sizeof(header) / 4u) - 1u) &&
           c->io->program(to, &words[0], 1u) && slot_valid(c, to);
}

void boot_core_init(boot_core_t *core, const boot_io_t *io, uint16_t board)
{
    memset(core, 0, sizeof(*core));
    core->io = io;
    core->board = board;
}

static dfu_result_t install(boot_core_t *c, uint32_t payload_crc, dfu_event_t event)
{
    const uint32_t from_crc = slot_crc(c, DFU_APP_SLOT);
    c->flags_known = false;
    if(!slot_valid(c, DFU_STAGING_SLOT))
    {
        /* Repeated command after the first one finished. */
        return (slot_valid(c, DFU_APP_SLOT) &&
                (slot_header(c, DFU_APP_SLOT)->payload_crc == payload_crc)) ?
               DFU_OK : DFU_ERR_STATE;
    }
    if(slot_header(c, DFU_STAGING_SLOT)->payload_crc != payload_crc)
    {
        return DFU_ERR_IMAGE_CRC;
    }
    /* Only a confirmed application may replace the backup. */
    if(slot_valid(c, DFU_APP_SLOT) && app_confirmed(c) &&
       (!slot_valid(c, DFU_BACKUP_SLOT) ||
        (slot_header(c, DFU_BACKUP_SLOT)->payload_crc !=
         slot_header(c, DFU_APP_SLOT)->payload_crc)) &&
       !slot_copy(c, DFU_APP_SLOT, DFU_BACKUP_SLOT, true))
    {
        return DFU_ERR_FLASH;
    }
    if(!slot_copy(c, DFU_STAGING_SLOT, DFU_APP_SLOT, false) ||
       !slot_retire(c, DFU_STAGING_SLOT))
    {
        return DFU_ERR_FLASH;
    }
    log_event(c, event, from_crc);
    return DFU_OK;
}

/* Swap back to the backup. It goes through staging so that every step can lose
 * power, and the application it replaces becomes the new backup. */
static dfu_result_t rollback(boot_core_t *c, uint32_t payload_crc)
{
    c->flags_known = false;
    c->receiving = false;
    if(slot_valid(c, DFU_APP_SLOT) && (slot_crc(c, DFU_APP_SLOT) == payload_crc))
    {
        return DFU_OK; /* repeated command, or already running it */
    }
    if(!slot_valid(c, DFU_BACKUP_SLOT))
    {
        return DFU_ERR_STATE;
    }
    if(slot_crc(c, DFU_BACKUP_SLOT) != payload_crc)
    {
        return DFU_ERR_IMAGE_CRC;
    }
    if(!slot_copy(c, DFU_BACKUP_SLOT, DFU_STAGING_SLOT, false))
    {
        return DFU_ERR_FLASH;
    }
    return install(c, payload_crc, DFU_EVENT_USER_ROLLBACK);
}

static bool select_image(boot_core_t *c, bool crashed)
{
    const uint32_t from_crc = slot_crc(c, DFU_APP_SLOT);
    c->flags_known = false;
    if(!slot_valid(c, DFU_APP_SLOT))
    {
        if(slot_valid(c, DFU_STAGING_SLOT))
        {
            if(!slot_copy(c, DFU_STAGING_SLOT, DFU_APP_SLOT, false))
            {
                return false;
            }
            log_event(c, DFU_EVENT_FINISHED, 0u);
        }
        else if(!slot_valid(c, DFU_BACKUP_SLOT) ||
                !slot_copy(c, DFU_BACKUP_SLOT, DFU_APP_SLOT, true))
        {
            return false;
        }
        else
        {
            log_event(c, DFU_EVENT_REPAIRED, 0u);
        }
    }
    /* A power-up says nothing about the image. Hangs do not hide here: the
     * watchdog runs before an unconfirmed application is started. */
    if(!crashed)
    {
        return true;
    }
    if(app_confirmed(c))
    {
        if(((slot_header(c, DFU_APP_SLOT)->build_profile & DFU_PROFILE_HEALTHY_MARK) == 0u) ||
           (c->early_crashes < DFU_MAX_CRASHES))
        {
            return true;
        }
    }
    else for(uint32_t i = 0u; i < (DFU_MAX_CRASHES - 1u); i++)
    {
        const uint32_t address = DFU_APP_SLOT + DFU_ATTEMPT_OFFSET + (4u * i);
        const uint32_t zero = 0u;
        if(slot_word(c, address) == UINT32_MAX)
        {
            return c->io->program(address, &zero, 1u);
        }
    }
    /* Crash number DFU_MAX_CRASHES: restore the last good application. Without
     * a backup, or with the same image in it, there is nothing better to run. */
    if(slot_valid(c, DFU_BACKUP_SLOT) && (slot_crc(c, DFU_BACKUP_SLOT) != slot_crc(c, DFU_APP_SLOT)))
    {
        if(!slot_retire(c, DFU_STAGING_SLOT) ||
           !slot_copy(c, DFU_BACKUP_SLOT, DFU_APP_SLOT, true))
        {
            return false;
        }
        log_event(c, DFU_EVENT_ROLLED_BACK, from_crc);
    }
    return true;
}

bool boot_core_select(boot_core_t *c, bool crashed)
{
    if(c->select_failures >= DFU_MAX_COPY_FAILURES)
    {
        return false; /* do not wear the flash out; keep listening */
    }
    if(select_image(c, crashed))
    {
        return true;
    }
    c->select_failures++;
    return false;
}

static void reply(const boot_core_t *c, uint8_t command, uint8_t b1, uint8_t b2,
                  dfu_result_t status, uint32_t value)
{
    uint8_t data[8] = {(uint8_t)(command | 0x80u), b1, b2, (uint8_t)status};
    dfu_put32(&data[4], value);
    c->io->reply(data);
}

static uint8_t slot_flags(boot_core_t *c)
{
    if(!c->flags_known)
    {
        c->flags = 0u;
        if(slot_valid(c, DFU_APP_SLOT))
        {
            c->flags |= DFU_STATUS_APP_VALID;
            if(app_confirmed(c)) c->flags |= DFU_STATUS_APP_CONFIRMED;
        }
        if(slot_valid(c, DFU_STAGING_SLOT)) c->flags |= DFU_STATUS_STAGING_VALID;
        if(slot_valid(c, DFU_BACKUP_SLOT)) c->flags |= DFU_STATUS_BACKUP_VALID;
        c->flags_known = true;
    }
    return c->flags;
}

static dfu_result_t begin(boot_core_t *c, uint32_t size, uint32_t payload_crc)
{
    if((size < (DFU_HEADER_SIZE + 1024u)) || (size > DFU_SLOT_SIZE) || ((size & 3u) != 0u))
    {
        return DFU_ERR_SIZE;
    }
    if(c->receiving && (c->next_block == 0u) && (c->total_size == size) &&
       (c->payload_crc == payload_crc))
    {
        return DFU_OK; /* repeated command: already erased */
    }
    c->receiving = false;
    c->flags_known = false;
    if(!slot_retire(c, DFU_STAGING_SLOT) || !c->io->erase(DFU_STAGING_SLOT, size))
    {
        return DFU_ERR_FLASH;
    }
    c->total_size = size;
    c->payload_crc = payload_crc;
    c->next_block = 0u;
    c->frame_map = 0u;
    c->receiving = true;
    return DFU_OK;
}

static dfu_result_t write_block(boot_core_t *c, uint32_t block, uint32_t crc)
{
    if(!c->receiving)
    {
        return DFU_ERR_STATE;
    }
    if((c->next_block != 0u) && (block == (c->next_block - 1u)))
    {
        return DFU_OK; /* our previous acknowledgement was lost */
    }
    const uint32_t offset = block * DFU_BLOCK_SIZE;
    if((block != c->next_block) || (offset >= c->total_size))
    {
        return DFU_ERR_SEQUENCE;
    }
    if(c->frame_map != UINT32_MAX)
    {
        return DFU_ERR_MISSING;
    }
    if(dfu_crc32(0u, c->block, DFU_BLOCK_SIZE) != crc)
    {
        c->frame_map = 0u;
        return DFU_ERR_BLOCK_CRC;
    }
    uint32_t words = (c->total_size - offset) / 4u;
    if(words > (DFU_BLOCK_SIZE / 4u))
    {
        words = DFU_BLOCK_SIZE / 4u;
    }
    /* The header page stays in RAM until the payload has been verified. */
    uint32_t in_header = 0u;
    while((in_header < words) && ((offset + (4u * in_header)) < DFU_HEADER_SIZE))
    {
        c->header[(offset / 4u) + in_header] = c->block[in_header];
        in_header++;
    }
    if((in_header < words) &&
       !c->io->program(DFU_STAGING_SLOT + offset + (4u * in_header),
                       &c->block[in_header], words - in_header))
    {
        c->receiving = false;
        return DFU_ERR_FLASH;
    }
    c->next_block++;
    c->frame_map = 0u;
    return DFU_OK;
}

static dfu_result_t end(boot_core_t *c)
{
    const dfu_header_t *h = (const dfu_header_t *)(const void *)c->header;
    if(!c->receiving)
    {
        /* Repeated command after the first one succeeded. */
        return ((c->payload_crc != 0u) && slot_valid(c, DFU_STAGING_SLOT) &&
                (slot_header(c, DFU_STAGING_SLOT)->payload_crc == c->payload_crc)) ?
               DFU_OK : DFU_ERR_STATE;
    }
    if((c->next_block * DFU_BLOCK_SIZE) < c->total_size)
    {
        return DFU_ERR_SEQUENCE;
    }
    c->receiving = false;
    c->flags_known = false;
    const dfu_result_t result = dfu_header_check(h, c->board);
    if(result != DFU_OK)
    {
        return result;
    }
    if(((h->payload_size + DFU_HEADER_SIZE) != c->total_size) ||
       (h->payload_crc != c->payload_crc))
    {
        return DFU_ERR_SIZE;
    }
    if(dfu_crc32(0u, c->io->map(DFU_STAGING_SLOT + DFU_HEADER_SIZE), h->payload_size) !=
       h->payload_crc)
    {
        return DFU_ERR_IMAGE_CRC;
    }
    if(!c->io->program(DFU_STAGING_SLOT + 4u, &c->header[1], (sizeof(*h) / 4u) - 1u) ||
       !c->io->program(DFU_STAGING_SLOT, &c->header[0], 1u))
    {
        return DFU_ERR_FLASH;
    }
    return dfu_image_check(c->io->map(DFU_STAGING_SLOT), c->board);
}

void boot_core_on_frame(boot_core_t *c, uint32_t id, const uint8_t d[8])
{
    if(id == DFU_CAN_ID_DATA)
    {
        const uint32_t frame = d[0] & 31u;
        if(c->receiving && ((d[0] >> 5) == (c->next_block & 7u)))
        {
            memcpy((uint8_t *)c->block + (frame * DFU_BYTES_PER_FRAME), &d[1],
                   DFU_BYTES_PER_FRAME);
            c->frame_map |= 1u << frame;
        }
        return;
    }
    if(id != DFU_CAN_ID_CMD)
    {
        return;
    }
    if((d[0] == DFU_CMD_ENTER) || (d[0] == DFU_CMD_RESCUE))
    {
        if((d[1] == 'D') && (d[2] == 'F') && (d[3] == 'U') && (d[4] == c->board))
        {
            c->session = true;
            reply(c, DFU_CMD_ENTER, DFU_PROTO_VERSION, slot_flags(c), DFU_OK,
                  ((c->flags & DFU_STATUS_APP_VALID) != 0u) ?
                  slot_header(c, DFU_APP_SLOT)->payload_crc : 0u);
        }
        return;
    }
    if(!c->session)
    {
        return;
    }
    dfu_result_t result;
    switch(d[0])
    {
        case DFU_CMD_BEGIN:
            result = begin(c, dfu_get32(d) >> 8, dfu_get32(&d[4]));
            reply(c, d[0], 0u, 0u, result, 0u);
            break;
        case DFU_CMD_WRITE:
            result = write_block(c, (uint32_t)d[1] | ((uint32_t)d[2] << 8), dfu_get32(&d[4]));
            reply(c, d[0], d[1], d[2], result,
                  (result == DFU_ERR_MISSING) ? ~c->frame_map : c->next_block);
            break;
        case DFU_CMD_END:
            result = end(c);
            reply(c, d[0], 0u, 0u, result, 0u);
            break;
        case DFU_CMD_INSTALL:
            result = install(c, dfu_get32(&d[4]), DFU_EVENT_INSTALLED);
            reply(c, d[0], 0u, 0u, result, 0u);
            break;
        case DFU_CMD_ROLLBACK:
            result = rollback(c, dfu_get32(&d[4]));
            reply(c, d[0], 0u, 0u, result, 0u);
            break;
        case DFU_CMD_INFO:
        {
            const dfu_log_entry_t *const last = dfu_log_last(c->io->map(DFU_LOG_BASE), NULL);
            uint32_t value = DFU_BOOT_VERSION;
            if(last != NULL)
            {
                value |= ((uint32_t)last->event << 8) | (last->sequence << 16);
            }
            if(d[1] == 1u)
            {
                value = ((slot_flags(c) & DFU_STATUS_BACKUP_VALID) != 0u) ?
                        slot_crc(c, DFU_BACKUP_SLOT) : 0u;
            }
            if(d[1] == 2u)
            {
                const uint32_t slot = ((slot_flags(c) & DFU_STATUS_APP_VALID) != 0u) ?
                                      DFU_APP_SLOT : DFU_BACKUP_SLOT;
                value = ((c->flags & (DFU_STATUS_APP_VALID | DFU_STATUS_BACKUP_VALID)) == 0u) ? 0u :
                        ((uint32_t)slot_header(c, slot)->series_cells |
                         ((uint32_t)(slot_header(c, slot)->build_profile & ~DFU_PROFILE_HEALTHY_MARK) << 16));
            }
            reply(c, d[0], d[1], (uint8_t)c->board, DFU_OK, value);
            break;
        }
        case DFU_CMD_RUN:
            c->run_requested = true;
            reply(c, d[0], 0u, 0u, DFU_OK, 0u);
            break;
        default:
            break;
    }
}

void boot_core_on_write(boot_core_t *c, const uint8_t command[8], const uint8_t *block)
{
    const uint32_t index = (uint32_t)command[1] | ((uint32_t)command[2] << 8);
    if(command[0] != DFU_CMD_WRITE)
    {
        return;
    }
    if(c->receiving && (index == c->next_block))
    {
        memcpy(c->block, block, DFU_BLOCK_SIZE);
        c->frame_map = UINT32_MAX;
    }
    boot_core_on_frame(c, DFU_CAN_ID_CMD, command);
}
