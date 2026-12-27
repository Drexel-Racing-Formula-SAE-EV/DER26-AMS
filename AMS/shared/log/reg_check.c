/* reg_check.c - see reg_check.h. IDENTICAL COPY in DER26-AMS and DER26-ECU.
 * Author: Mahad Faisal* (2026) */
#include "shared/log/reg_check.h"

#include <stddef.h>

static uint32_t read_entry(const reg_entry_t *entry)
{
    uint32_t value = entry->first[0] & entry->mask;
    for(uint8_t i = 1u; i < entry->count; i++)
    {
        value = ((value << 5u) | (value >> 27u)) ^ (entry->first[i] & entry->mask);
    }
    return value;
}

void reg_check_run(reg_check_t *check, const reg_entry_t *table, uint8_t count,
                   reg_report_t report, void *context)
{
    for(uint8_t i = 0u; (i < count) && (i < REG_CHECK_MAX); i++)
    {
        const uint32_t now = read_entry(&table[i]);
        if(!check->started)
        {
            check->seen[i] = now;
        }
        else if((now != check->seen[i]) && (now == check->next[i]))
        {
            const uint32_t was = check->seen[i];
            check->seen[i] = now;
            report(context, (uint8_t)(i + 1u), table[i].name, was, now);
        }
        check->next[i] = now;
    }
    check->started = true;
}

uint8_t reg_brownout_code(uint32_t flash_optcr)
{
    return (uint8_t)(4u - ((flash_optcr >> 2u) & 3u));
}

const char *reg_brownout_name(uint8_t code)
{
    static const char *const name[] = {
        "not known", "off (1.8 V)", "level 1 (2.1 V)", "level 2 (2.4 V)", "level 3 (2.7 V)" };
    return name[(code < (sizeof(name) / sizeof(name[0]))) ? code : 0u];
}
