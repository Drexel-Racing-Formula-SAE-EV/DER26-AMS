/*
 * stuck_thermistor_unit_test.c
 * Author: Mahad Faisal* (2026)
 *
 * Stuck thermistor selector warning, fed one mux position per scan like the
 * real temperature scan.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "logic/cells/stuck_thermistor.h"

static unsigned failures;
#define CHECK(x) do { if(!(x)) { printf("FAIL %d: %s\n", __LINE__, #x); failures++; } } while(0)

#define NONE 0xFFu
static accumulator_t acc, before;
static ams_stuck_thermistor_t st;
static uint8_t stuck_seg, stuck_group;      /* NONE = healthy */
static uint32_t bad_mask;                   /* sensors of stuck_seg that read open */
static int noise_codes;

static int noise(void)
{
    return noise_codes ? (rand() % ((2 * noise_codes) + 1)) - noise_codes : 0;
}

/* Uniform pack: same temperature everywhere, 1 % parts (up to +-80 codes). */
static int part_offset(unsigned seg, unsigned sensor)
{
    return (int)(((seg * 7u + sensor) * 53u) % 161u) - 80;
}

static void visit(unsigned pos, bool read_ok)
{
    memset(acc.updated_temp_mask, 0, sizeof(acc.updated_temp_mask));
    acc.smb.temp_visit_generation++;
    acc.smb.temp_repeat_visit = !read_ok;
    for(unsigned seg = 0u; seg < NSMBS; seg++)
    {
        acc.smb.temp_scheduled_mask[seg] = (1UL << pos) | (1UL << (pos + 8u)) | (1UL << (pos + 16u));
        for(unsigned sensor = pos; read_ok && (sensor < NTEMPS); sensor += 8u)
        {
            const bool here = seg == stuck_seg;
            const bool stuck = here && ((sensor / 8u) == stuck_group);
            const unsigned source = stuck ? (stuck_group * 8u) + 3u : sensor;

            if(here && ((bad_mask & (1UL << sensor)) != 0u))
            {
                acc.temp_raw_code[seg][sensor] = -9960; /* open: not a valid update */
                continue;
            }
            acc.temp_raw_code[seg][sensor] = (int16_t)(6667 + part_offset(seg, source) + noise());
            acc.updated_temp_mask[seg] |= 1UL << sensor;
        }
    }
    memcpy(&before, &acc, sizeof(acc));
    ams_stuck_thermistor_step(&st, &acc);
    CHECK(memcmp(&before, &acc, sizeof(acc)) == 0);  /* temperatures untouched */
    ams_stuck_thermistor_step(&st, &acc);            /* same visit counts once */
}

static void sweeps(unsigned n)
{
    while(n-- != 0u) for(unsigned pos = 0u; pos < 8u; pos++) visit(pos, true);
}

static void restart(uint8_t seg, uint8_t group, uint32_t bad, int noise_level)
{
    memset(&acc, 0, sizeof(acc));
    ams_stuck_thermistor_init(&st);
    stuck_seg = seg; stuck_group = group; bad_mask = bad; noise_codes = noise_level;
}

int main(void)
{
    const uint8_t last = (uint8_t)(NSMBS - 1u);

    /* Every selector: 9 sweeps and 7 of 8 positions do not warn, 10 do. */
    for(uint8_t group = 0u; group < AMS_STUCK_THERM_GROUPS; group++)
    {
        restart(last, group, 0u, 4);
        sweeps(9u);
        CHECK(!st.warning);
        for(unsigned pos = 0u; pos < 7u; pos++) visit(pos, true);
        CHECK(!st.warning);
        visit(7u, true);
        CHECK(st.warning && (st.stuck_groups[last] == (1u << group)));
        for(uint8_t seg = 0u; seg < last; seg++) CHECK(st.stuck_groups[seg] == 0u);
        sweeps(300u);
        CHECK(st.warning);

        /* It clears on the first full sweep with different readings, and needs
         * ten new ones to come back. */
        stuck_group = NONE;
        sweeps(1u);
        CHECK(!st.warning && (st.stuck_groups[last] == 0u));
        stuck_group = group;
        sweeps(9u);
        CHECK(!st.warning);
        sweeps(1u);
        CHECK(st.warning);
    }

    /* A failed visit is read again: it neither adds a sweep nor breaks the row. */
    restart(0u, 1u, 0u, 4);
    sweeps(9u);
    for(unsigned pos = 0u; pos < 8u; pos++) { visit(pos, false); visit(pos, true); }
    CHECK(st.warning && (st.stuck_groups[0] == 2u));

    /* Healthy pack at one temperature, quiet and noisy. */
    for(int level = 0; level <= 3; level++)
    {
        restart(NONE, NONE, 0u, level);
        for(unsigned n = 0u; n < 500u; n++) { sweeps(1u); CHECK(!st.warning); }
    }

    /* Open sensors that share one code are ignored: alone they never warn, and
     * two of them do not hide a stuck selector. Below six there is no verdict. */
    restart(0u, NONE, 0xFFu, 0);
    sweeps(20u);
    CHECK(!st.warning);
    restart(0u, 0u, 0x81u, 4);
    sweeps(10u);
    CHECK(st.warning && (st.stuck_groups[0] == 1u));
    restart(0u, 0u, 0x83u, 4);
    sweeps(20u);
    CHECK(!st.warning);

    ams_stuck_thermistor_init(NULL);
    ams_stuck_thermistor_step(NULL, &acc);
    ams_stuck_thermistor_step(&st, NULL);

    if(failures != 0u) { printf("FAIL stuck thermistor selector: %u checks\n", failures); return 1; }
    puts("PASS stuck thermistor selector: 10 sweeps, clear, retry, healthy and open sensors");
    return 0;
}
