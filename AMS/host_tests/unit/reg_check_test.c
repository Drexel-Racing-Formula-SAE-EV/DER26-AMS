/*
 * reg_check_test.c
 * Author: Mahad Faisal* (2026)
 * IDENTICAL COPY in DER26-AMS and DER26-ECU (host_tests/unit).
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "logic/faults/reg_check.h"

static uint32_t reg[6];
static unsigned reports;
static uint8_t number;
static uint32_t was, is;
static char name[24];

static void report(void *context, uint8_t n, const char *text, uint32_t a, uint32_t b)
{
    assert(context == reg);
    reports++; number = n; was = a; is = b;
    snprintf(name, sizeof(name), "%s", text);
}

int main(void)
{
    static const reg_entry_t table[] = {
        { "ONE", &reg[0], 1u, 0xFFFFFFF0u }, { "ROW", &reg[1], 4u, UINT32_MAX }, { "LAST", &reg[5], 1u, UINT32_MAX } };
    reg_check_t check = {0};
#define RUN() reg_check_run(&check, table, 3u, report, reg)
    for(unsigned i = 0u; i < 6u; i++) reg[i] = 0x11111111u * i;
    for(unsigned i = 0u; i < 5u; i++) RUN();
    assert(reports == 0u);
    reg[0] ^= 0x0Fu;                        /* bits the firmware changes itself */
    RUN(); RUN();
    assert(reports == 0u);
    reg[0] ^= 0x100u; RUN(); reg[0] ^= 0x100u; RUN(); RUN();
    assert(reports == 0u);                  /* set up again within the second */
    reg[0] ^= 0x100u; RUN(); assert(reports == 0u); RUN();
    assert(reports == 1u && number == 1u && strcmp(name, "ONE") == 0 && was == 0u && is == 0x100u);
    for(unsigned i = 0u; i < 5u; i++) RUN();
    assert(reports == 1u);                  /* once per change */
    /* Every single bit of a row is seen, and so is its return. */
    for(unsigned r = 1u; r < 6u; r++)
    {
        for(unsigned bit = 0u; bit < 32u; bit++)
        {
            reports = 0u;
            reg[r] ^= 1u << bit; RUN(); RUN();
            assert(reports == 1u && number == ((r < 5u) ? 2u : 3u));
            reg[r] ^= 1u << bit; RUN(); RUN();
            assert(reports == 2u);
        }
    }
    assert(reg_brownout_code(0x0u) == 4u && reg_brownout_code(0x4u) == 3u);
    assert(reg_brownout_code(0x8u) == 2u && reg_brownout_code(0xFFFFFFFCu) == 1u);
    assert(strstr(reg_brownout_name(4u), "level 3") != NULL && strcmp(reg_brownout_name(9u), "not known") == 0);
    puts("PASS a setup register that changes is reported once, with its name");
    return 0;
}
