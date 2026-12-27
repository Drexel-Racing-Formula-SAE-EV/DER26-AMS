/* interrupts_off.c - see interrupts_off.h. IDENTICAL COPY in DER26-AMS and DER26-ECU.
 * Author: Mahad Faisal* (2026) */
#include "shared/diag/interrupts_off.h"

#if (defined(ECU_BENCH_INTERRUPTS_OFF) && ECU_BENCH_INTERRUPTS_OFF) || \
    (defined(AMS_BENCH_INTERRUPTS_OFF) && AMS_BENCH_INTERRUPTS_OFF)
#include "FreeRTOS.h"
#include "main.h"

void __real_vPortEnterCritical(void);
void __real_vPortExitCritical(void);
void __wrap_vPortEnterCritical(void);
void __wrap_vPortExitCritical(void);

/* All of it is read and written with the interrupts off. */
static uint32_t depth, start, caller, longest, longest_at;

__attribute__((noinline)) void __wrap_vPortEnterCritical(void)
{
    const uint32_t from = (uint32_t)(uintptr_t)__builtin_return_address(0) & ~1u;
    __real_vPortEnterCritical();
    if(depth++ == 0u)
    {
        caller = from;
        start = DWT->CYCCNT;
    }
}

__attribute__((noinline)) void __wrap_vPortExitCritical(void)
{
    if((depth != 0u) && (--depth == 0u))
    {
        const uint32_t took = DWT->CYCCNT - start;
        if(took > longest)
        {
            longest = took;
            longest_at = caller;
        }
    }
    __real_vPortExitCritical();
}

uint32_t interrupts_off_longest(uint32_t *where)
{
    __real_vPortEnterCritical();
    const uint32_t cycles = longest;
    *where = longest_at;
    __real_vPortExitCritical();
    return cycles;
}
#endif
