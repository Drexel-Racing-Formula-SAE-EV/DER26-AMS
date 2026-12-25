/*
 * ams_problem_log.c
 * Author: Mahad Faisal* (2026)
 */
#include "logic/faults/ams_problem_log.h"

void ams_status_reason_encode(const ams_status_reason_t *r, uint8_t sequence, uint8_t payload[8])
{
    payload[0] = (uint8_t)((r->flags & 0x0Fu) | (uint8_t)(sequence << 4u));
    payload[1] = (uint8_t)(r->blockers >> 16u);
    payload[2] = (uint8_t)(r->blockers >> 8u);
    payload[3] = (uint8_t)r->blockers;
    payload[4] = r->limit_reason;
    payload[5] = (uint8_t)((r->place << 4u) | (r->segment & 0x0Fu));
    payload[6] = r->index;
    payload[7] = r->detail;
}

static uint8_t step_u8(uint32_t now, uint32_t last, uint32_t most)
{
    const uint32_t step = (uint32_t)(now - last);
    return (uint8_t)((step > most) ? most : step);
}

void ams_noise_encode(const ams_noise_count_t *now, const ams_noise_count_t *last,
                      uint8_t sequence, uint8_t payload[8])
{
    payload[0] = (uint8_t)((sequence << 4u) | step_u8(now->bus_off, last->bus_off, 15u));
    for(uint8_t i = 0u; i < AMS_NOISE_CHIPS; i++)
    {
        payload[1u + i] = step_u8(now->bad_reply[i], last->bad_reply[i], 255u);
    }
    payload[5] = step_u8(now->spi_error, last->spi_error, 255u);
    payload[6] = step_u8(now->rejected_current, last->rejected_current, 255u);
    payload[7] = (uint8_t)((now->brownout_code << 5u) | (now->reg_changed & 0x1Fu));
}

void ams_supply_encode(const ams_supply_t *s, uint8_t page, uint8_t sequence, uint8_t payload[8])
{
    const bool processor = page >= AMS_NOISE_CHIPS;
    const uint16_t last = processor ? s->dips : (uint16_t)s->digital_mv;
    payload[0] = (uint8_t)((sequence << 4u) | (page & 0x0Fu));
    payload[1] = (uint8_t)((s->valid ? 1u : 0u) | (processor ? ((uint32_t)s->reset_reason << 4u) : 0u));
    payload[2] = (uint8_t)((uint16_t)s->supply_mv >> 8u);
    payload[3] = (uint8_t)s->supply_mv;
    payload[4] = (uint8_t)((uint16_t)s->temp_deci_c >> 8u);
    payload[5] = (uint8_t)s->temp_deci_c;
    payload[6] = (uint8_t)(last >> 8u);
    payload[7] = (uint8_t)last;
}
