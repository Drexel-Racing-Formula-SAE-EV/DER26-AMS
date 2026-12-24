/*
 * reg_check.h - finds setup registers that changed after start-up.
 * Author: Mahad Faisal* (2026)
 * IDENTICAL COPY in DER26-AMS (AMS/logic/faults) and DER26-ECU (ECU/logic/faults).
 *
 * Noise can flip a bit in a peripheral's setup without any other sign. The board
 * gives a table of registers, this keeps a copy of them and compares it once per
 * second. Log only: nothing is written back.
 */
#ifndef REG_CHECK_H
#define REG_CHECK_H
#include <stdbool.h>
#include <stdint.h>

#define REG_CHECK_MAX 40u

typedef struct
{
    const char *name;
    const volatile uint32_t *first;
    uint8_t count;              /* registers in a row; more than one: compared as a sum */
    uint32_t mask;              /* bits that the firmware does not change by itself */
} reg_entry_t;

typedef struct
{
    bool started;
    uint32_t seen[REG_CHECK_MAX];
    uint32_t next[REG_CHECK_MAX];
} reg_check_t;

/* number: place in the table, from 1. */
typedef void (*reg_report_t)(void *context, uint8_t number, const char *name,
                             uint32_t was, uint32_t is);

/* The first call copies the registers. Later ones report each change once, when it
 * was there in two calls: the firmware sets up CAN again after a bus error. */
void reg_check_run(reg_check_t *check, const reg_entry_t *table, uint8_t count,
                   reg_report_t report, void *context);

/* Brown-out level in FLASH_OPTCR. 0: not known, 1: off, 2 to 4: level 1 to 3. */
uint8_t reg_brownout_code(uint32_t flash_optcr);
const char *reg_brownout_name(uint8_t code);
#endif
