/*
 * values.h - a table of named values that a laptop can read over CAN (Tools/live in DER26-ECU).
 * Author: Mahad Faisal* (2026)
 *
 * The same file in DER26-AMS and DER26-ECU. No RTOS, no HAL, no heap, and no way to write a
 * value: the table holds only const pointers.
 *
 * Request, 8 bytes:  op, index low, index high, part, 0, 0, 0, 0
 * Reply, 8 bytes:    op | 0x80, index low, index high, status, data 0 to 3, low byte first
 *
 *   COUNT  data = number of values in bits 0 to 15, DER_VALUES_VERSION above
 *   INFO   part 0 to 3: four characters of the name each, 4: unit, 5: type, 6: scale as a float
 *   READ   data = the value: a float for DER_F32, otherwise the integer, with its sign extended
 *   TABLE  data = der_values_fingerprint(): a laptop that knows this table need not ask for names
 *
 * Real value = value * scale. Op 4 is not used: it was "write" in the draft.
 */
#ifndef VALUES_H
#define VALUES_H
#include <stdbool.h>
#include <stdint.h>

#define DER_ID_TO_ECU   0x7D0u
#define DER_ID_FROM_ECU 0x7D1u
#define DER_ID_TO_AMS   0x7D2u
#define DER_ID_FROM_AMS 0x7D3u

#define DER_VALUES_VERSION      1u
#define DER_VALUES_PER_SECOND 100u      /* requests; the rest is dropped and counted */
#define DER_NAME_CHARS         16u
#define DER_UNIT_CHARS          4u

enum { DER_OP_COUNT = 1, DER_OP_INFO = 2, DER_OP_READ = 3, DER_OP_TABLE = 5 };
enum { DER_OK = 0, DER_NOT_FOUND = 1, DER_BAD_PART = 2 };

typedef enum { DER_F32, DER_U32, DER_I32, DER_U16, DER_I16, DER_U8, DER_I8, DER_BOOL } der_type_t;

typedef struct {
    char name[DER_NAME_CHARS + 1u];     /* lower case, one word */
    char unit[DER_UNIT_CHARS + 1u];
    uint8_t type;                       /* der_type_t */
    float scale;
    const volatile void *at;            /* read with one access of its size, or */
    uint32_t (*get)(uint8_t argument);  /* a function that gives the raw 32 bits */
    uint8_t argument;
} der_value_t;

/* The _Generic refuses a variable of another type than the table says. */
#define DER_CTYPE(v) _Generic((v), float: DER_F32, uint32_t: DER_U32, int32_t: DER_I32, \
    uint16_t: DER_U16, int16_t: DER_I16, uint8_t: DER_U8, int8_t: DER_I8, bool: DER_BOOL)
#define DER_VALUE(n, u, s, v)      { .name = (n), .unit = (u), .scale = (s), .type = DER_CTYPE(v), .at = &(v) }
#define DER_CALL(n, u, s, t, f, a) { .name = (n), .unit = (u), .scale = (s), .type = (t), .get = (f), .argument = (a) }

typedef struct {
    const der_value_t *table;
    uint16_t count;
    uint32_t second_ms;                 /* begin of the second that is counted */
    uint32_t in_second, answered, dropped;
} der_values_t;

uint32_t der_values_fingerprint(const der_values_t *v);     /* of all names, units, types and scales */

/* True: send reply. False: it was no request, or there were too many this second. Call it from
 * one task only. */
bool der_values_answer(der_values_t *v, uint32_t now_ms, const uint8_t request[8], uint8_t length,
                       uint8_t reply[8]);
#endif
