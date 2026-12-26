/* shared/values: every type, names, the limit of requests, and random requests never change a value. */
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
static der_values_t v = { .table = table, .count = COUNT };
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
        if(i & 1u) { request[0] %= 6u; request[2] = 0u; request[1] %= 12u; }
        const uint8_t length = (i % 16u) ? 8u : (uint8_t)(i / 16u % 16u);
        const bool known = length == 8u && (request[0] == 1u || request[0] == 2u || request[0] == 3u || request[0] == 5u);
        const bool sent = der_values_answer(&v, i * 11u, request, length, reply);
        assert(sent == known);
    }
    assert(!memcmp(&is, &was, sizeof(is)));
    printf("PASS values: every type, names, 100 requests a second, 20 million random requests\n");
    return 0;
}
