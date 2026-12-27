/* run_stats.c - see run_stats.h. IDENTICAL COPY in DER26-AMS and DER26-ECU.
 * Author: Mahad Faisal* (2026) */
#include "shared/log/run_stats.h"

void can_errors_note(can_errors_t *e, uint32_t lec)
{
    switch(lec)
    {
    case 1u: e->stuff++; break;
    case 2u: e->form++;  break;
    case 3u: e->ack++;   break;
    case 4u:
    case 5u: e->bit++;   break;
    case 6u: e->crc++;   break;
    default: break;
    }
}

void run_stats_task_encode(const run_task_t *t, uint8_t d[8])
{
    d[0] = t->task;
    d[1] = t->fpu;
    d[2] = (uint8_t)(t->cpu_permille >> 8u);
    d[3] = (uint8_t)t->cpu_permille;
    d[4] = (uint8_t)(t->longest_10us >> 8u);
    d[5] = (uint8_t)t->longest_10us;
    d[6] = (uint8_t)(t->stack_free >> 8u);
    d[7] = (uint8_t)t->stack_free;
}

static uint8_t since(uint32_t now, uint32_t last)
{
    const uint32_t n = now - last;
    return (n > 255u) ? UINT8_MAX : (uint8_t)n;
}

void can_errors_encode(const can_errors_t *now, const can_errors_t *last, uint8_t transmit,
                       uint8_t receive, uint8_t sequence, uint8_t d[8])
{
    d[0] = sequence;
    d[1] = since(now->stuff, last->stuff);
    d[2] = since(now->form, last->form);
    d[3] = since(now->ack, last->ack);
    d[4] = since(now->bit, last->bit);
    d[5] = since(now->crc, last->crc);
    d[6] = transmit;
    d[7] = receive;
}

uint32_t rtos_pair(uint32_t high, uint32_t low)
{
    return (((high > 255u) ? 255u : high) << 8u) | ((low > 255u) ? 255u : low);
}

void rtos_page_encode(rtos_page_t kind, uint8_t which, uint32_t a, uint32_t b, uint32_t c, uint8_t d[8])
{
    const uint32_t number[3] = {a, b, c};
    d[0] = (uint8_t)kind;
    d[1] = which;
    for(uint32_t i = 0u; i < 3u; i++)
    {
        const uint32_t n = (number[i] > UINT16_MAX) ? UINT16_MAX : number[i];
        d[2u + (2u * i)] = (uint8_t)(n >> 8u);
        d[3u + (2u * i)] = (uint8_t)n;
    }
}
