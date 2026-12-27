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

uint32_t der_event_word(const der_event_t *e, uint8_t word)
{
    switch(word)
    {
        case 0u: return e->ms;
        case 1u: return e->duration_ms;
        case 2u: return (uint32_t)e->value;
        default: return e->id | ((uint32_t)e->edge << 8) | ((uint32_t)e->segment << 16) | ((uint32_t)e->index << 24);
    }
}

bool der_text_word(const char *s, uint8_t word, uint32_t *out)
{
    if(s == NULL) return false;
    const uint32_t from = 4u * word, length = (uint32_t)strlen(s);
    *out = text(s, length, (from < length) ? from : length);
    return true;
}

bool der_hold_word(const der_hold_t *holds, uint8_t count, uint32_t number, uint8_t word, uint32_t *out)
{
    if(number >= count) return false;
    const der_hold_t *const h = &holds[number];
    *out = (word < 4u) ? text(h->name, DER_NAME_CHARS, 4u * word) : (word == 4u) ? text(h->unit, DER_UNIT_CHARS, 0u) :
           float_bits((word == 5u) ? h->lowest : h->highest);
    return true;
}

static const der_list_t *find_list(const der_values_t *v, uint8_t which)
{
    if((v->lists == NULL) || (which >= (uint8_t)DER_LISTS) || (v->lists[which].words == 0u)) return NULL;
    return &v->lists[which];
}

static uint8_t list_info(const der_list_t *l, uint8_t what, uint32_t *data)
{
    uint32_t first = 0u, next = l->count;
    if(l->range != NULL) l->range(&first, &next);
    if(what == 0u) *data = first;
    else if(what == 1u) *data = next;
    else if(what == 2u) *data = l->words;
    else return DER_BAD_PART;
    return DER_OK;
}

static uint8_t record(const der_list_t *l, uint32_t number, uint8_t word, uint32_t *data)
{
    if(word >= l->words) return DER_BAD_PART;
    if(l->text != NULL)
    {
        return ((number < l->count) && der_text_word(l->text(number), word, data)) ? DER_OK : DER_NOT_FOUND;
    }
    return l->read(number, word, data) ? DER_OK : DER_NOT_FOUND;
}

#if DER_BENCH_HOLDS
static uint8_t hold(der_values_t *v, uint32_t now, uint16_t which, uint8_t part, uint32_t raw, uint32_t *data)
{
    float value;
    memcpy(&value, &raw, sizeof(value));
    if(v->holds == NULL) return DER_READ_ONLY;
    if(which >= v->hold_count) return DER_NOT_FOUND;
    if(part > 1u) return DER_BAD_PART;
    der_held_t *const h = &v->held[which];
    if(part == 1u)
    {
        h->on = false;
        return DER_OK;
    }
    /* Not a number is not in the range either. */
    if(!((value >= v->holds[which].lowest) && (value <= v->holds[which].highest))) return DER_OUT_OF_RANGE;
    if(!v->may_hold())
    {
        h->on = false;
        return DER_NOT_NOW;
    }
    h->value = value;
    h->since_ms = now;
    h->on = true;
    *data = raw;
    return DER_OK;
}

bool der_held(const der_values_t *v, uint8_t which, uint32_t now, float *value)
{
    if((v->holds == NULL) || (which >= v->hold_count) || !v->held[which].on) return false;
    der_held_t *const h = &v->held[which];
    const int32_t age = (int32_t)(now - h->since_ms);   /* renewed after now was read: below 0 */
    if((age >= (int32_t)DER_HOLD_MS) || (age < -(int32_t)DER_HOLD_MS) || !v->may_hold())
    {
        h->on = false;
        return false;
    }
    *value = h->value;
    return true;
}
#else
bool der_held(const der_values_t *v, uint8_t which, uint32_t now, float *value)
{
    (void)v;
    (void)which;
    (void)now;
    (void)value;
    return false;
}
#endif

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
    if((op < DER_OP_COUNT) || (op > DER_OP_LIST)) return false;
    if(too_many(v, now_ms)) return false;

    const uint16_t index = (uint16_t)(request[1] | (request[2] << 8));
    uint8_t status = DER_OK;
    uint32_t data = 0u;
    const uint32_t sent = request[4] | ((uint32_t)request[5] << 8) | ((uint32_t)request[6] << 16) |
                          ((uint32_t)request[7] << 24);
    if(op == DER_OP_COUNT)
    {
        data = v->count | (DER_VALUES_VERSION << 16);
    }
    else if(op == DER_OP_TABLE)
    {
        data = der_values_fingerprint(v);
    }
    else if((op == DER_OP_LIST) || (op == DER_OP_RECORD))
    {
        const der_list_t *const l = find_list(v, (op == DER_OP_LIST) ? request[1] : (uint8_t)(request[2] >> 5));
        if(l == NULL) status = DER_NOT_FOUND;
        else if(op == DER_OP_LIST) status = list_info(l, request[2], &data);
        else if((uint8_t)sent != request[1]) status = DER_BAD_PART;
        else status = record(l, sent, request[2] & 0x1Fu, &data);
    }
    else if(op == DER_OP_HOLD)
    {
#if DER_BENCH_HOLDS
        status = hold(v, now_ms, index, request[3], sent, &data);
#else
        status = DER_READ_ONLY;
#endif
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
