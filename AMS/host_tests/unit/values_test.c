/* shared/values: every type, names, lists, held values, the limit of requests, and random requests
 * never change a value. Built twice: as in the car, and with DER_BENCH_HOLDS.
 * Author: Mahad Faisal* (2026) */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "shared/values/values.h"

static struct { float cell; uint32_t boots; int32_t offset; uint16_t count; int16_t temp; uint8_t fan; int8_t small; bool led; }
    is = { 3.612f, 4000000001u, -70000, 65535u, -12, 200u, -5, true }, was;
static uint32_t doubled(uint8_t argument) { return 2u * argument; }

static const der_value_t table[] = {
    DER_VALUE("cell_min_voltage", "V", 1.0f, is.cell),      /* 16 characters, the most */
    DER_VALUE("boots", "", 1.0f, is.boots),
    DER_VALUE("offset", "A", 0.1f, is.offset),
    DER_VALUE("count", "", 1.0f, is.count),
    DER_VALUE("temp", "C", 0.1f, is.temp),
    DER_VALUE("fan", "%", 1.0f, is.fan),
    DER_VALUE("small", "deg", 1.0f, is.small),
    DER_VALUE("led", "", 1.0f, is.led),
    DER_CALL("doubled", "byte", 1.0f, DER_U32, doubled, 21u),
};
#define COUNT (sizeof(table) / sizeof(table[0]))
/* A list whose oldest records disappear, as the events of the boards. */
static uint32_t rows = 5u;
#define KEPT 300u
static void row_range(uint32_t *first, uint32_t *next) { *first = (rows > KEPT) ? rows - KEPT : 0u; *next = rows; }
static bool row_read(uint32_t number, uint8_t word, uint32_t *out)
{
    const der_event_t e = { .ms = number, .duration_ms = 7u, .value = -3, .id = 1u, .edge = 0x11u, .segment = 2u, .index = 15u };
    uint32_t first, next;
    row_range(&first, &next);
    *out = der_event_word(&e, word);
    return (number >= first) && (number < next);
}
static const char *const names[] = { "a", "four", "exactly_24_characters_ok", "a text that is much too long for its record" };
static const char *name(uint32_t number) { return names[number]; }
static const der_hold_t holds[] = { { "fan", "%", 0.0f, 100.0f }, { "coolant_in", "C", -20.0f, 120.0f } };
static der_held_t held[2];
static bool allowed = true;
static bool may_hold(void) { return allowed; }
static bool hold_read(uint32_t number, uint8_t word, uint32_t *out) { return der_hold_word(holds, 2u, number, word, out); }
static void hold_range(uint32_t *first, uint32_t *next) { *first = 0u; *next = 2u; }
static const der_list_t lists[DER_LISTS] = {
    [DER_LIST_EVENTS] = { .words = DER_EVENT_WORDS, .range = row_range, .read = row_read },
    [DER_LIST_EVENT_NAMES] = DER_TEXT_LIST(6u, 4u, name),
    [DER_LIST_HOLDS] = { .words = DER_HOLD_WORDS, .range = hold_range, .read = hold_read },
};
static der_values_t v = { .table = table, .count = COUNT, .lists = lists, .holds = holds, .held = held,
                          .hold_count = 2u, .may_hold = may_hold };
static uint32_t now;
static uint8_t reply[8];

static uint32_t ask(uint8_t op, uint16_t index, uint8_t part, uint32_t in)
{
    const uint8_t request[8] = { op, (uint8_t)index, (uint8_t)(index >> 8), part, (uint8_t)in, (uint8_t)(in >> 8), (uint8_t)(in >> 16), (uint8_t)(in >> 24) };
    now += 10u;
    assert(der_values_answer(&v, now, request, 8u, reply));
    assert(reply[0] == (op | 0x80u));
    return (uint32_t)reply[4] | (uint32_t)reply[5] << 8 | (uint32_t)reply[6] << 16 | (uint32_t)reply[7] << 24;
}
static float as_float(uint32_t raw) { float f; memcpy(&f, &raw, 4); return f; }

static uint32_t record(uint8_t list, uint32_t number, uint8_t word)
{
    return ask(DER_OP_RECORD, (uint16_t)((number & 0xFFu) | (uint32_t)word << 8 | (uint32_t)list << 13), 0u, number);
}
static uint32_t about(uint8_t list, uint8_t what) { return ask(DER_OP_LIST, (uint16_t)(list | what << 8), 0u, 0u); }

static void test_lists(void)
{
    assert(about(DER_LIST_EVENTS, 0) == 0u && about(DER_LIST_EVENTS, 1) == 5u && about(DER_LIST_EVENTS, 2) == 4u && reply[3] == DER_OK);
    (void)about(DER_LIST_EVENTS, 3);
    assert(reply[3] == DER_BAD_PART);
    (void)about(DER_LIST_CRASH, 0);
    assert(reply[3] == DER_NOT_FOUND);
    (void)about(200u, 0);
    assert(reply[3] == DER_NOT_FOUND);
    rows = 70000u;      /* more than fits in two bytes */
    assert(about(DER_LIST_EVENTS, 0) == 69700u && record(DER_LIST_EVENTS, 69999u, 0) == 69999u && reply[3] == DER_OK);
    assert(record(DER_LIST_EVENTS, 69999u, 1) == 7u && (int32_t)record(DER_LIST_EVENTS, 69999u, 2) == -3);
    assert(record(DER_LIST_EVENTS, 69999u, 3) == 0x0F021101u);
    (void)record(DER_LIST_EVENTS, 69699u, 0);
    assert(reply[3] == DER_NOT_FOUND);
    (void)record(DER_LIST_EVENTS, 70000u, 0);
    assert(reply[3] == DER_NOT_FOUND);
    (void)record(DER_LIST_EVENTS, 69999u, 4);
    assert(reply[3] == DER_BAD_PART);
    (void)ask(DER_OP_RECORD, 1u | DER_LIST_EVENTS << 13, 0u, 69999u);     /* the two numbers do not agree */
    assert(reply[3] == DER_BAD_PART);
    for(uint32_t i = 0u; i < 4u; i++)
    {
        char out[25] = {0};
        for(uint8_t w = 0u; w < 6u; w++) { const uint32_t t = record(DER_LIST_EVENT_NAMES, i, w); memcpy(out + 4u * w, &t, 4u); }
        assert(!strncmp(out, names[i], 24u) && strlen(out) == (strlen(names[i]) < 24u ? strlen(names[i]) : 24u));
    }
    (void)record(DER_LIST_EVENT_NAMES, 4u, 0);
    assert(reply[3] == DER_NOT_FOUND);
    assert(as_float(record(DER_LIST_HOLDS, 1u, 5)) == -20.0f && as_float(record(DER_LIST_HOLDS, 1u, 6)) == 120.0f);
}

static uint32_t raw(float f) { uint32_t r; memcpy(&r, &f, 4); return r; }
static void test_holds(void)
{
    float value = 5.0f;
#if DER_BENCH_HOLDS
    assert(!der_held(&v, 0u, now, &value) && value == 5.0f);
    assert(as_float(ask(DER_OP_HOLD, 0u, 0u, raw(60.0f))) == 60.0f && reply[3] == DER_OK);
    assert(der_held(&v, 0u, now, &value) && value == 60.0f && !der_held(&v, 1u, now, &value));
    /* Lets go by itself, and not before */
    assert(der_held(&v, 0u, now + DER_HOLD_MS - 1u, &value) && !der_held(&v, 0u, now + DER_HOLD_MS, &value));
    assert(!der_held(&v, 0u, now, &value));
    /* Renewed right after the task read the clock */
    (void)ask(DER_OP_HOLD, 0u, 0u, raw(10.0f));
    assert(der_held(&v, 0u, now - 1u, &value) && value == 10.0f);
    (void)ask(DER_OP_HOLD, 0u, 1u, 0u);
    assert(reply[3] == DER_OK && !der_held(&v, 0u, now, &value));
    /* Refused */
    const float wrong[] = { -0.1f, 100.1f, NAN, INFINITY, -INFINITY };
    for(uint32_t i = 0u; i < 5u; i++) { (void)ask(DER_OP_HOLD, 0u, 0u, raw(wrong[i])); assert(reply[3] == DER_OUT_OF_RANGE); }
    (void)ask(DER_OP_HOLD, 2u, 0u, raw(1.0f));
    assert(reply[3] == DER_NOT_FOUND);
    (void)ask(DER_OP_HOLD, 0u, 2u, raw(1.0f));
    assert(reply[3] == DER_BAD_PART && !held[0].on && !held[1].on);
    /* Not allowed any more: lets go at once, and does not come back by itself */
    (void)ask(DER_OP_HOLD, 1u, 0u, raw(90.0f));
    allowed = false;
    assert(!der_held(&v, 1u, now, &value));
    allowed = true;
    assert(!der_held(&v, 1u, now, &value));
    allowed = false;
    (void)ask(DER_OP_HOLD, 1u, 0u, raw(90.0f));
    assert(reply[3] == DER_NOT_NOW && !held[1].on);
    allowed = true;
#else
    (void)ask(DER_OP_HOLD, 0u, 0u, raw(60.0f));
    assert(reply[3] == DER_READ_ONLY && !held[0].on && !der_held(&v, 0u, now, &value) && value == 5.0f);
#endif
}

int main(void)
{
    was = is;
    assert(ask(DER_OP_COUNT, 0, 0, 0) == (COUNT | DER_VALUES_VERSION << 16));
    assert(as_float(ask(DER_OP_READ, 0, 0, 0)) == 3.612f);
    assert(ask(DER_OP_READ, 1, 0, 0) == 4000000001u);
    assert((int32_t)ask(DER_OP_READ, 2, 0, 0) == -70000);
    assert(ask(DER_OP_READ, 3, 0, 0) == 65535u);
    assert((int32_t)ask(DER_OP_READ, 4, 0, 0) == -12);
    assert(ask(DER_OP_READ, 5, 0, 0) == 200u);
    assert((int32_t)ask(DER_OP_READ, 6, 0, 0) == -5);
    assert(ask(DER_OP_READ, 7, 0, 0) == 1u);
    assert(ask(DER_OP_READ, 8, 0, 0) == 42u);
    for(uint16_t i = 0; i < COUNT; i++)
    {
        char name[17] = {0}, unit[5] = {0};
        for(uint8_t part = 0; part < 4; part++) { const uint32_t t = ask(DER_OP_INFO, i, part, 0); memcpy(name + 4 * part, &t, 4); }
        const uint32_t u = ask(DER_OP_INFO, i, 4, 0);
        memcpy(unit, &u, 4);
        assert(!strcmp(name, table[i].name) && !strcmp(unit, table[i].unit));
        assert(ask(DER_OP_INFO, i, 5, 0) == table[i].type && as_float(ask(DER_OP_INFO, i, 6, 0)) == table[i].scale);
    }
    (void)ask(DER_OP_INFO, 0, 7, 0);
    assert(reply[3] == DER_BAD_PART);
    (void)ask(DER_OP_READ, COUNT, 0, 0);
    assert(reply[3] == DER_NOT_FOUND);
    (void)ask(DER_OP_READ, 65535u, 0, 0);
    assert(reply[3] == DER_NOT_FOUND);
    /* The fingerprint is another one after any change of the table */
    const uint32_t print = ask(DER_OP_TABLE, 0, 0, 0);
    for(uint32_t change = 0; change < 5u; change++)
    {
        der_value_t copy[COUNT];
        memcpy(copy, table, sizeof(copy));
        der_values_t other = { .table = copy, .count = COUNT };
        assert(der_values_fingerprint(&other) == print);
        if(change == 0u) copy[3].name[4]++;
        else if(change == 1u) copy[2].unit[0] = 'V';
        else if(change == 2u) copy[8].type = DER_F32;
        else if(change == 3u) copy[0].scale = 0.1f;
        else other.count--;
        assert(der_values_fingerprint(&other) != print);
    }

    test_lists();
    test_holds();

    /* At most 100 a second, also when the clock runs over */
    v.second_ms = now = UINT32_MAX - 1500u;
    v.in_second = v.dropped = 0u;
    uint32_t answers = 0u;
    const uint8_t read[8] = { DER_OP_READ };
    for(uint32_t ms = 0; ms < 3000u; ms++) answers += der_values_answer(&v, now + ms, read, 8u, reply);
    assert(answers == 300u && v.dropped == 2700u);

    /* Anything on the bus: no crash, no answer to what is no request, no value changes */
    v.dropped = 0u;
    srand(1);
    for(uint32_t i = 0; i < 20000000u; i++)
    {
        uint8_t request[8];
        const uint32_t a = (uint32_t)rand(), b = (uint32_t)rand();
        memcpy(request, &a, 4);
        memcpy(request + 4, &b, 4);
        if(i & 1u) { request[0] %= 9u; request[2] &= (i & 2u) ? 0xE7u : 0u; if(request[0] == DER_OP_RECORD && (i & 4u)) request[4] = request[1]; if(request[0] != DER_OP_RECORD) request[1] %= 12u; }
        const uint8_t length = (i % 16u) ? 8u : (uint8_t)(i / 16u % 16u);
        const bool known = length == 8u && request[0] >= 1u && request[0] <= 7u;
        const bool sent = der_values_answer(&v, i * 11u, request, length, reply);
        assert(sent == known);
    }
    assert(!memcmp(&is, &was, sizeof(is)));
    printf("PASS values: every type, names, 100 requests a second, 20 million random requests\n");
    return 0;
}
