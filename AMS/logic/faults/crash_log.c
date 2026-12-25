/* crash_log.c - see crash_log.h. IDENTICAL COPY in DER26-AMS and DER26-ECU. */
#include "logic/faults/crash_log.h"

#include <stddef.h>
#include <string.h>

#define CRASH_TIMES_MAGIC 0x48535243u
#define CRASH_LOG_RECORDS (CRASH_LOG_SIZE / (uint32_t)sizeof(crash_record_t))

/* Same CRC-32 as dfu_shared.c, which builds without the bootloader do not have. */
static uint32_t record_crc(const crash_record_t *record)
{
    const uint8_t *p = (const uint8_t *)record;
    uint32_t crc = UINT32_MAX;
    for(size_t i = 0u; i < offsetof(crash_record_t, crc); i++)
    {
        crc ^= p[i];
        for(uint32_t bit = 0u; bit < 8u; bit++)
        {
            crc = (crc >> 1u) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

static bool read_at(const crash_flash_t *flash, uint32_t index, crash_record_t *out, bool *blank)
{
    memcpy(out, flash->map(CRASH_LOG_BASE + (index * (uint32_t)sizeof(*out))), sizeof(*out));
    const uint8_t *const p = (const uint8_t *)out;
    *blank = true;
    for(size_t i = 0u; i < sizeof(*out); i++) *blank = *blank && (p[i] == 0xFFu);
    return !*blank && (out->crc == record_crc(out));
}

bool crash_log_append(const crash_flash_t *flash, crash_record_t *record)
{
    crash_record_t old;
    uint32_t next = 0u;
    uint32_t last = 0u;
    bool blank = false;
    if(flash == NULL) return false;
    /* Behind the last used place, also when a power loss damaged that one. */
    for(uint32_t i = 0u; i < CRASH_LOG_RECORDS; i++)
    {
        if(read_at(flash, i, &old, &blank)) last = old.sequence;
        if(!blank) next = i + 1u;
    }
    record->sequence = last + 1u;
    record->reserved = 0u;
    record->crc = record_crc(record);
    if(next >= CRASH_LOG_RECORDS)
    {
        if(!flash->erase(CRASH_LOG_BASE, CRASH_LOG_SIZE)) return false;
        next = 0u;
    }
    return flash->program(CRASH_LOG_BASE + (next * (uint32_t)sizeof(*record)),
                          (const uint32_t *)(const void *)record,
                          (uint32_t)sizeof(*record) / 4u);
}

bool crash_log_read(const crash_flash_t *flash, uint32_t back, crash_record_t *out)
{
    bool blank;
    if(flash == NULL) return false;
    for(uint32_t i = CRASH_LOG_RECORDS; i != 0u; i--)
    {
        if(read_at(flash, i - 1u, out, &blank) && (back-- == 0u)) return true;
    }
    memset(out, 0, sizeof(*out));
    return false;
}

static uint32_t times_check(const crash_times_t *t)
{
    return ~(t->magic ^ t->age_ms[0] ^ (t->age_ms[1] << 1u));
}

static uint32_t add_ms(uint32_t a, uint32_t b)
{
    return (b > (UINT32_MAX - a)) ? UINT32_MAX : (a + b);
}

bool crash_may_reset(crash_times_t *t, uint32_t uptime_ms)
{
    if((t->magic != CRASH_TIMES_MAGIC) || (t->check != times_check(t)))
    {
        t->magic = CRASH_TIMES_MAGIC;
        t->age_ms[0] = UINT32_MAX;
        t->age_ms[1] = UINT32_MAX;
    }
    const bool third = add_ms(t->age_ms[1], uptime_ms) < CRASH_RESET_WINDOW_MS;
    t->age_ms[1] = add_ms(t->age_ms[0], uptime_ms);
    t->age_ms[0] = 0u;
    t->check = times_check(t);
    return !third;
}

/* Byte 0: part, copy << 4. 1: low byte of the sequence. 2-3: a small value,
 * 4-7: a word, both big-endian. */
void crash_frame_encode(const crash_record_t *r, uint8_t part, uint8_t copy, uint8_t d[8])
{
    uint32_t small = 0u;
    uint32_t word = 0u;
    switch(part)
    {
    case 0u: small = ((uint32_t)r->kind << 8u) | r->reason; word = r->boot; break;
    case 1u: small = r->stuck_tasks;     word = r->pc;           break;
    case 2u: small = r->reset_flags;     word = r->lr;           break;
    case 3u: small = r->sequence >> 8u;  word = r->cfsr;         break;
    case 4u: small = r->board;           word = r->firmware_crc; break;
    case 5u:                             word = r->uptime_ms;    break;
    default:                             word = r->detail;       break;
    }
    d[0] = (uint8_t)((part & 0x0Fu) | (uint8_t)(copy << 4u));
    d[1] = (uint8_t)r->sequence;
    d[2] = (uint8_t)(small >> 8u);
    d[3] = (uint8_t)small;
    d[4] = (uint8_t)(word >> 24u);
    d[5] = (uint8_t)(word >> 16u);
    d[6] = (uint8_t)(word >> 8u);
    d[7] = (uint8_t)word;
}

bool crash_frame_decode(crash_record_t *r, uint8_t *have, const uint8_t d[8])
{
    const uint8_t part = d[0] & 0x0Fu;
    const uint32_t small = ((uint32_t)d[2] << 8u) | d[3];
    const uint32_t word = ((uint32_t)d[4] << 24u) | ((uint32_t)d[5] << 16u) |
                          ((uint32_t)d[6] << 8u) | d[7];
    if(part >= CRASH_FRAME_PARTS) return false;
    if((*have == 0u) || ((uint8_t)r->sequence != d[1]))
    {
        memset(r, 0, sizeof(*r));
        r->sequence = d[1];
        *have = 0u;
    }
    switch(part)
    {
    case 0u: r->kind = d[2]; r->reason = d[3]; r->boot = word; break;
    case 1u: r->stuck_tasks = small;     r->pc = word;           break;
    case 2u: r->reset_flags = d[3];      r->lr = word;           break;
    case 3u: r->sequence |= small << 8u; r->cfsr = word;         break;
    case 4u: r->board = d[3];            r->firmware_crc = word; break;
    case 5u: r->uptime_ms = word;        break;
    default: r->detail = word;           break;
    }
    *have |= (uint8_t)(1u << part);
    return *have == ((1u << CRASH_FRAME_PARTS) - 1u);
}
