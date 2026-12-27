/* ams_event_log.c - see ams_event_log.h. Author: Mahad Faisal* (2026) */
#include "app/diagnostics/ams_event_log.h"

#include <math.h>

#define END_AFTER_MS 100u       /* a flickering signal is one event */

#define EVENT_NAME(name, text, test) text,
static const char *const names[AMS_EVENT_COUNT] = {
    AMS_BMS_BLOCK_TABLE(EVENT_NAME)
    "bms_ok_high", "limit_held", "limit_backup", "chip_reset", "can_bus_off",
};

static struct { bool on; uint32_t start_ms, last_ms; } state[AMS_EVENT_COUNT];
static der_event_t row[AMS_EVENT_ROWS];
static volatile uint32_t head;          /* rows since the start */
static uint32_t resets_seen, bus_offs_seen;

const char *ams_event_name(uint32_t id) { return (id < (uint32_t)AMS_EVENT_COUNT) ? names[id] : NULL; }

void ams_event_log_range(uint32_t *first, uint32_t *next)
{
    const uint32_t end = head;
    /* The oldest one may be overwritten right now. */
    *first = (end < AMS_EVENT_ROWS) ? 0u : (end - AMS_EVENT_ROWS + 1u);
    *next = end;
}

bool ams_event_log_read(uint32_t number, der_event_t *out)
{
    uint32_t first, next;
    *out = row[number % AMS_EVENT_ROWS];
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    ams_event_log_range(&first, &next);     /* after the copy: it was still there */
    return (number >= first) && (number < next);
}

/* What the reason is about, and which cell or thermistor. */
static void describe(const app_data_t *d, uint8_t id, der_event_t *e)
{
    if((id == (uint8_t)AMS_EVENT_VOLTAGE) || (id == (uint8_t)AMS_EVENT_VOLTAGE_STOP))
    {
        const bool low = d->undervoltage_fault;
        const float volt = low ? d->min_voltage : d->max_voltage;
        e->value = isfinite(volt) ? (int32_t)(volt * 1000.0f) : 0;
        e->segment = (uint8_t)((low ? d->min_voltage_seg : d->max_voltage_seg) + 1u);
        e->index = (uint8_t)((low ? d->min_voltage_cell : d->max_voltage_cell) + 1u);
    }
    else if((id == (uint8_t)AMS_EVENT_TEMP) || (id == (uint8_t)AMS_EVENT_TEMP_STOP))
    {
        e->value = isfinite(d->max_temp) ? (int32_t)(d->max_temp * 10.0f) : 0;
        e->segment = (uint8_t)(d->max_temp_seg + 1u);
        e->index = (uint8_t)(d->max_temp_sensor + 1u);
    }
    else if((id == (uint8_t)AMS_EVENT_CURRENT) || (id == (uint8_t)AMS_EVENT_FUSE))
    {
        e->value = isfinite(d->current) ? (int32_t)(d->current * 10.0f) : 0;
    }
    else if(id == (uint8_t)AMS_EVENT_CHIP_RESET) e->value = (int32_t)d->adbms_device_reset_count;
    else if(id == (uint8_t)AMS_EVENT_CAN_BUS_OFF) e->value = (int32_t)d->can_busoff_count;
}

static void add(const app_data_t *d, uint8_t id, uint8_t edge, uint32_t ms, uint32_t duration)
{
    der_event_t e = { .ms = ms, .duration_ms = duration, .id = id, .edge = edge };
    describe(d, id, &e);
    row[head % AMS_EVENT_ROWS] = e;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    head = head + 1u;
}

static void update(const app_data_t *d, uint8_t id, bool active, uint32_t now)
{
    if(active)
    {
        state[id].last_ms = now;
        if(state[id].on) return;
        state[id].on = true;
        state[id].start_ms = now;
        add(d, id, DER_EVENT_START, now, 0u);
    }
    else if(state[id].on && ((uint32_t)(now - state[id].last_ms) >= END_AFTER_MS))
    {
        state[id].on = false;
        add(d, id, DER_EVENT_END, now, state[id].last_ms - state[id].start_ms);
    }
}

void ams_event_log_sample(const app_data_t *d, uint32_t now)
{
    const uint32_t blockers = d->bms_supervisor_blockers;
    for(uint8_t bit = 0u; bit < (uint8_t)AMS_EVENT_BMS_OK; bit++)
    {
        update(d, bit, ((blockers >> bit) & 1u) != 0u, now);
    }
    update(d, AMS_EVENT_BMS_OK, d->bms_state, now);
    update(d, AMS_EVENT_LIMIT_HELD, d->power_state.limit_held != 0u, now);
    update(d, AMS_EVENT_LIMIT_BACKUP, d->power_state.backup_active != 0u, now);
    const uint32_t resets = d->adbms_device_reset_count, bus_offs = d->can_busoff_count;
    update(d, AMS_EVENT_CHIP_RESET, resets != resets_seen, now);
    update(d, AMS_EVENT_CAN_BUS_OFF, bus_offs != bus_offs_seen, now);
    resets_seen = resets;
    bus_offs_seen = bus_offs;
}
