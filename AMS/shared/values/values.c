/* values.c - see values.h. Author: Mahad Faisal* (2026) */
#include "values.h"

#include <stddef.h>
#include <string.h>

static uint32_t float_bits(float value)
{
    uint32_t raw;
    memcpy(&raw, &value, sizeof(raw));
    return raw;
}

static uint32_t mix(uint32_t hash, uint32_t value)      /* FNV-1a, one byte */
{
    return (hash ^ (value & 0xFFu)) * 16777619u;
}

uint32_t der_values_fingerprint(const der_values_t *v)
{
    uint32_t hash = 2166136261u;
    for(uint32_t i = 0u; i < v->count; i++)
    {
        const der_value_t *const e = &v->table[i];
        for(uint32_t c = 0u; c < DER_NAME_CHARS; c++) hash = mix(hash, (uint8_t)e->name[c]);
        for(uint32_t c = 0u; c < DER_UNIT_CHARS; c++) hash = mix(hash, (uint8_t)e->unit[c]);
        hash = mix(hash, e->type);
        for(uint32_t b = 0u; b < 4u; b++) hash = mix(hash, float_bits(e->scale) >> (8u * b));
    }
    return hash;
}

static uint32_t text(const char *s, uint32_t room, uint32_t from)
{
    uint32_t out = 0u;
    for(uint32_t i = 0u; (i < 4u) && ((from + i) < room); i++) out |= (uint32_t)(uint8_t)s[from + i] << (8u * i);
    return out;
}

static uint32_t read_raw(const der_value_t *e)
{
    if(e->get != NULL) return e->get(e->argument);
    switch((der_type_t)e->type)
    {
        case DER_F32:
        case DER_U32:
        case DER_I32: return *(const volatile uint32_t *)e->at;
        case DER_U16: return *(const volatile uint16_t *)e->at;
        case DER_I16: return (uint32_t)(int32_t)*(const volatile int16_t *)e->at;
        case DER_U8: return *(const volatile uint8_t *)e->at;
        case DER_I8: return (uint32_t)(int32_t)*(const volatile int8_t *)e->at;
        case DER_BOOL: return *(const volatile bool *)e->at ? 1u : 0u;
        default: return 0u;
    }
}

static uint8_t info(const der_value_t *e, uint8_t part, uint32_t *data)
{
    if(part < (DER_NAME_CHARS / 4u)) *data = text(e->name, DER_NAME_CHARS, 4u * part);
    else if(part == 4u) *data = text(e->unit, DER_UNIT_CHARS, 0u);
    else if(part == 5u) *data = e->type;
    else if(part == 6u) *data = float_bits(e->scale);
    else return DER_BAD_PART;
    return DER_OK;
}

static bool too_many(der_values_t *v, uint32_t now)
{
    if((uint32_t)(now - v->second_ms) >= 1000u)
    {
        v->second_ms = now;
        v->in_second = 0u;
    }
    if(v->in_second >= DER_VALUES_PER_SECOND)
    {
        v->dropped++;
        return true;
    }
    v->in_second++;
    return false;
}

bool der_values_answer(der_values_t *v, uint32_t now_ms, const uint8_t request[8], uint8_t length,
                       uint8_t reply[8])
{
    if(length != 8u) return false;
    const uint8_t op = request[0];
    if((op != DER_OP_COUNT) && (op != DER_OP_INFO) && (op != DER_OP_READ) && (op != DER_OP_TABLE)) return false;
    if(too_many(v, now_ms)) return false;

    const uint16_t index = (uint16_t)(request[1] | (request[2] << 8));
    uint8_t status = DER_OK;
    uint32_t data = 0u;
    if(op == DER_OP_COUNT)
    {
        data = v->count | (DER_VALUES_VERSION << 16);
    }
    else if(op == DER_OP_TABLE)
    {
        data = der_values_fingerprint(v);
    }
    else if(index >= v->count)
    {
        status = DER_NOT_FOUND;
    }
    else if(op == DER_OP_INFO)
    {
        status = info(&v->table[index], request[3], &data);
    }
    else
    {
        data = read_raw(&v->table[index]);
    }

    reply[0] = (uint8_t)(op | 0x80u);
    reply[1] = (uint8_t)index;
    reply[2] = (uint8_t)(index >> 8);
    reply[3] = status;
    for(uint32_t i = 0u; i < 4u; i++) reply[4u + i] = (uint8_t)(data >> (8u * i));
    v->answered++;
    return true;
}
