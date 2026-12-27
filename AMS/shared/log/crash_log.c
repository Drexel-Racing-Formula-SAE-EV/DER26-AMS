/* crash_log.c - see crash_log.h. IDENTICAL COPY in DER26-AMS and DER26-ECU.
 * Author: Mahad Faisal* (2026) */
#include "shared/log/crash_log.h"

#include <stddef.h>
#include <string.h>

#define CRASH_TIMES_MAGIC 0x48535243u
#define CRASH_LOG_RECORDS (CRASH_LOG_SIZE / (uint32_t)sizeof(crash_record_t))

/* Same CRC-32 as dfu_shared.c, which builds without the bootloader do not have. */
static uint32_t record_crc(const void *record)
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

/* Behind the last used place, also when a power loss damaged that one. */
static uint32_t next_place(const crash_flash_t *flash, uint32_t *last_sequence)
{
    crash_record_t old;
    uint32_t next = 0u;
    bool blank = false;
    *last_sequence = 0u;
    for(uint32_t i = 0u; i < CRASH_LOG_RECORDS; i++)
    {
        if(read_at(flash, i, &old, &blank)) *last_sequence = old.sequence;
        if(!blank) next = i + 1u;
    }
    return next;
}

static bool program_at(const crash_flash_t *flash, uint32_t index, const void *record)
{
    return flash->program(CRASH_LOG_BASE + (index * (uint32_t)sizeof(crash_record_t)),
                          (const uint32_t *)record, (uint32_t)sizeof(crash_record_t) / 4u);
}

bool crash_log_append(const crash_flash_t *flash, crash_record_t *record)
{
    uint32_t last;
    if(flash == NULL) return false;
    uint32_t next = next_place(flash, &last);
    record->sequence = last + 1u;
    record->reserved = 0u;
    record->crc = record_crc(record);
    if(next >= (CRASH_LOG_RECORDS - 1u)) /* the calls must fit too */
    {
        if(!flash->erase(CRASH_LOG_BASE, CRASH_LOG_SIZE)) return false;
        next = 0u;
    }
    return program_at(flash, next, record);
}

void crash_calls_seal(crash_calls_t *calls, uint8_t board, uint32_t sequence)
{
    calls->sequence = sequence;
    calls->board = board;
    calls->kind = CRASH_CALLS;
    calls->version = 1u;
    calls->crc = record_crc(calls);
}

bool crash_calls_valid(const crash_calls_t *calls)
{
    return (calls->kind == (uint8_t)CRASH_CALLS) && (calls->count <= CRASH_CALLS_MAX) &&
           (calls->crc == record_crc(calls));
}

bool crash_calls_append(const crash_flash_t *flash, const crash_calls_t *calls)
{
    uint32_t last;
    if(flash == NULL) return false;
    const uint32_t next = next_place(flash, &last);
    return (next < CRASH_LOG_RECORDS) && (last == calls->sequence) && program_at(flash, next, calls);
}

bool crash_calls_read(const crash_flash_t *flash, uint32_t sequence, crash_calls_t *out)
{
    for(uint32_t i = CRASH_LOG_RECORDS; (flash != NULL) && (i != 0u); i--)
    {
        memcpy(out, flash->map(CRASH_LOG_BASE + ((i - 1u) * (uint32_t)sizeof(*out))), sizeof(*out));
        if(crash_calls_valid(out) && (out->sequence == sequence)) return true;
    }
    memset(out, 0, sizeof(*out));
    return false;
}

bool crash_log_read(const crash_flash_t *flash, uint32_t back, crash_record_t *out)
{
    bool blank;
    if(flash == NULL) return false;
    for(uint32_t i = CRASH_LOG_RECORDS; i != 0u; i--)
    {
        if(read_at(flash, i - 1u, out, &blank) && (out->kind != (uint8_t)CRASH_CALLS) &&
           (back-- == 0u)) return true;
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

/* Parts 7 to 13: byte 0 and 1 as above, then two addresses of 24 bits. Bit 23: code in
 * the fast RAM at 0, else in the flash at 0x08000000. */
static uint32_t calls_place(const crash_calls_t *calls, uint32_t index)
{
    const uint32_t a = (index < CRASH_CALLS_MAX) ? calls->address[index] : 0u;
    return (a == 0u) ? 0u : ((a & 0x007FFFFFu) | ((a < 0x08000000u) ? 0x00800000u : 0u));
}

void crash_calls_encode(const crash_calls_t *calls, uint8_t part, uint8_t copy, uint8_t d[8])
{
    d[0] = (uint8_t)(((CRASH_FRAME_PARTS + part) & 0x0Fu) | (uint8_t)(copy << 4u));
    d[1] = (uint8_t)calls->sequence;
    for(uint32_t i = 0u; i < 2u; i++)
    {
        const uint32_t a = calls_place(calls, (2u * (uint32_t)part) + i);
        d[2u + (3u * i)] = (uint8_t)(a >> 16u);
        d[3u + (3u * i)] = (uint8_t)(a >> 8u);
        d[4u + (3u * i)] = (uint8_t)a;
    }
}

void crash_calls_decode(crash_calls_t *calls, const uint8_t d[8])
{
    const uint8_t part = d[0] & 0x0Fu;
    if((part < CRASH_FRAME_PARTS) || (part >= (CRASH_FRAME_PARTS + CRASH_CALLS_PARTS))) return;
    if((calls->kind != (uint8_t)CRASH_CALLS) || ((uint8_t)calls->sequence != d[1]))
    {
        memset(calls, 0, sizeof(*calls));
        calls->kind = CRASH_CALLS;
        calls->sequence = d[1];
    }
    for(uint32_t i = 0u; i < 2u; i++)
    {
        const uint32_t index = (2u * (uint32_t)(part - CRASH_FRAME_PARTS)) + i;
        const uint32_t a = ((uint32_t)d[2u + (3u * i)] << 16u) | ((uint32_t)d[3u + (3u * i)] << 8u) |
                           d[4u + (3u * i)];
        if((index >= CRASH_CALLS_MAX) || (a == 0u)) continue;
        calls->address[index] = (a & 0x007FFFFFu) | (((a & 0x00800000u) != 0u) ? 0u : 0x08000000u);
        if(calls->count <= index) calls->count = (uint8_t)(index + 1u);
    }
}
