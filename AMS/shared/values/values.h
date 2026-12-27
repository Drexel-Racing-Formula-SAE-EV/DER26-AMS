/*
 * values.h - what a laptop can ask a board for over CAN (Tools/live in DER26-ECU): named values,
 * and lists of anything larger than eight bytes, such as the last events or the last crash.
 * Author: Mahad Faisal* (2026)
 *
 * The same file in DER26-AMS and DER26-ECU. No RTOS, no HAL, no heap, and no way to write a
 * value: the tables hold only const pointers. The one exception is a build for the bench with
 * DER_BENCH_HOLDS, see der_hold_t.
 *
 * Request, 8 bytes:  op, index low, index high, part, 0, 0, 0, 0
 * Reply, 8 bytes:    op | 0x80, index low, index high, status, data 0 to 3, low byte first
 *
 *   COUNT  data = number of values in bits 0 to 15, DER_VALUES_VERSION above
 *   INFO   part 0 to 3: four characters of the name each, 4: unit, 5: type, 6: scale as a float
 *   READ   data = the value: a float for DER_F32, otherwise the integer, with its sign extended
 *   TABLE  data = der_values_fingerprint(): a laptop that knows this table need not ask for names
 *
 *   LIST   index = list | what << 8. data = what: 0 the first record number, 1 the one after the
 *          last, 2 the 32-bit words of a record
 *   RECORD index = lowest byte of the record number | word << 8 | list << 13, and the whole number
 *          in bytes 4 to 7 of the request. data = that word. NOT_FOUND when it is overwritten
 *   HOLD   index = number of the held value, part 0: hold it at the float in bytes 4 to 7, or go
 *          on holding it, 1: let go. data = the value it is held at. READ_ONLY in a normal build
 *
 * Real value = value * scale. A laptop asks for each word again until it has it, so a large
 * record needs no memory here, and a lost message costs one word. A board without LIST or
 * RECORD does not answer them.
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

enum { DER_OP_COUNT = 1, DER_OP_INFO = 2, DER_OP_READ = 3, DER_OP_HOLD = 4, DER_OP_TABLE = 5,
       DER_OP_RECORD = 6, DER_OP_LIST = 7 };
enum { DER_OK = 0, DER_NOT_FOUND = 1, DER_BAD_PART = 2, DER_OUT_OF_RANGE = 3, DER_NOT_NOW = 4,
       DER_READ_ONLY = 5 };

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

/* ---- Lists of records. The numbers of the records only grow, so nothing is mixed up when a new
 * one comes in between. The same list has the same number on both boards. */
typedef enum
{
    DER_LIST_BUILD,         /* text of 32 characters: 0 the build profile */
    DER_LIST_EVENTS,        /* der_event_t, the newest ones since the start */
    DER_LIST_EVENT_NAMES,   /* text of 24 characters, the record number is the id */
    DER_LIST_CRASH,         /* crash_record_t and crash_calls_t of the last crash */
    DER_LIST_EVENTS_BEFORE, /* der_event_t, the last ones before the last reset */
    DER_LIST_RECORDING,     /* what the board recorded around a fault */
    DER_LIST_HOLDS,         /* text of 16 and 4 characters, lowest and highest as float */
    DER_LISTS               /* 8 at most */
} der_list_id_t;
#define DER_WORDS_MAX 32u

typedef struct {
    uint8_t words;                                      /* of a record. 0: no such list */
    void (*range)(uint32_t *first, uint32_t *next);     /* NULL: a text list from 0 to count */
    bool (*read)(uint32_t number, uint8_t word, uint32_t *out); /* false: not there any more */
    const char *(*text)(uint32_t number);
    uint16_t count;
} der_list_t;
#define DER_TEXT_LIST(w, n, f) { .words = (w), .count = (n), .text = (f) }

/* An event has a start and, when it is over, an end: two records. */
#define DER_EVENT_WORDS 4u
enum { DER_EVENT_START, DER_EVENT_END, DER_EVENT_ACTIVE };
typedef struct {
    uint32_t ms;            /* since the start of the board */
    uint32_t duration_ms;
    int32_t value;          /* what it means depends on the event */
    uint8_t id;
    uint8_t edge;           /* bits 0 to 3: DER_EVENT_*, bit 4: it would have shut down the car */
    uint8_t segment, index; /* from 1, 0: nowhere in particular */
} der_event_t;
uint32_t der_event_word(const der_event_t *e, uint8_t word);

/* ---- Bench only: hold an input or an output at a value, to test what depends on it. The laptop
 * says so again every second, and DER_HOLD_MS after the last time the board lets go by itself.
 * may_hold() is asked at each request and at each use. It never replaces a check: the place that
 * uses a held value decides that it cannot hide a real fault. */
#ifndef DER_BENCH_HOLDS
#define DER_BENCH_HOLDS 0
#endif
#define DER_HOLD_MS 2000u
typedef struct {
    char name[DER_NAME_CHARS + 1u];
    char unit[DER_UNIT_CHARS + 1u];
    float lowest, highest;
} der_hold_t;
/* For .read of a list: one word of a text, or of a held value. */
bool der_text_word(const char *s, uint8_t word, uint32_t *out);
#define DER_HOLD_WORDS 7u
bool der_hold_word(const der_hold_t *holds, uint8_t count, uint32_t number, uint8_t word, uint32_t *out);
typedef struct {
    volatile float value;
    volatile uint32_t since_ms;
    volatile bool on;
} der_held_t;

typedef struct {
    const der_value_t *table;
    uint16_t count;
    const der_list_t *lists;            /* DER_LISTS of them, or NULL */
    const der_hold_t *holds;            /* NULL: none */
    der_held_t *held;
    uint8_t hold_count;
    bool (*may_hold)(void);
    uint32_t second_ms;                 /* begin of the second that is counted */
    uint32_t in_second, answered, dropped;
} der_values_t;

uint32_t der_values_fingerprint(const der_values_t *v);     /* of all names, units, types and scales */

/* True: send reply. False: it was no request, or there were too many this second. Call it from
 * one task only. */
bool der_values_answer(der_values_t *v, uint32_t now_ms, const uint8_t request[8], uint8_t length,
                       uint8_t reply[8]);

/* Any task. True: use *value in place of the real one. Always false without DER_BENCH_HOLDS. */
bool der_held(const der_values_t *v, uint8_t which, uint32_t now_ms, float *value);
#endif
