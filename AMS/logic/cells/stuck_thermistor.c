/*
 * stuck_thermistor.c
 * Author: Mahad Faisal* (2026)
 *
 * Warning for a stuck thermistor selector. See stuck_thermistor.h.
 */

#include "logic/cells/stuck_thermistor.h"

#include <string.h>

#define ALL_SENSORS ((1UL << NTEMPS) - 1UL)

static bool group_reads_same(const int16_t code[NTEMPS],
                             uint32_t good_mask,
                             uint8_t group)
{
    int32_t low = INT16_MAX;
    int32_t high = INT16_MIN;
    uint8_t count = 0u;

    for(uint8_t n = 0u; n < AMS_STUCK_THERM_GROUP_SENSORS; n++)
    {
        const uint8_t sensor = (uint8_t)((group * AMS_STUCK_THERM_GROUP_SENSORS) + n);

        if((good_mask & (1UL << sensor)) == 0u)
        {
            continue;
        }
        if(code[sensor] < low) low = code[sensor];
        if(code[sensor] > high) high = code[sensor];
        count++;
    }

    return (count >= AMS_STUCK_THERM_MIN_SENSORS) &&
           ((high - low) <= AMS_STUCK_THERM_SAME_CODES);
}

void ams_stuck_thermistor_init(ams_stuck_thermistor_t *state)
{
    if(state != NULL)
    {
        memset(state, 0, sizeof(*state));
    }
}

void ams_stuck_thermistor_step(ams_stuck_thermistor_t *state,
                               const accumulator_t *acc)
{
    bool warning = false;

    if((state == NULL) || (acc == NULL) ||
       (state->visit_generation == acc->smb.temp_visit_generation))
    {
        return; /* no mux visit since the last call */
    }
    state->visit_generation = acc->smb.temp_visit_generation;

    /* updated_temp_mask holds only fresh readings that converted to a real
     * temperature, so open, shorted and unread sensors never get in. */
    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        const uint32_t visited = acc->smb.temp_scheduled_mask[seg];

        state->visited_mask |= visited;
        state->good_mask[seg] = (state->good_mask[seg] & ~visited) |
                                acc->updated_temp_mask[seg];
    }

    /* A failed channel is read again on the next scan. Wait for that. */
    if((state->visited_mask != ALL_SENSORS) || acc->smb.temp_repeat_visit)
    {
        return;
    }

    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        state->stuck_groups[seg] = 0u;
        for(uint8_t group = 0u; group < AMS_STUCK_THERM_GROUPS; group++)
        {
            uint8_t *sweeps = &state->same_sweeps[seg][group];

            if(!group_reads_same(acc->temp_raw_code[seg], state->good_mask[seg], group))
            {
                *sweeps = 0u;
            }
            else if(*sweeps < AMS_STUCK_THERM_SWEEPS)
            {
                (*sweeps)++;
            }

            if(*sweeps >= AMS_STUCK_THERM_SWEEPS)
            {
                state->stuck_groups[seg] |= (uint8_t)(1u << group);
                warning = true;
            }
        }
        state->good_mask[seg] = 0u;
    }
    state->visited_mask = 0u;
    state->warning = warning;
}
