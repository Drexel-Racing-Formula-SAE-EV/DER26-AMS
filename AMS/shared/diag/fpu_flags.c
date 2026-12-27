/* fpu_flags.c - see fpu_flags.h. IDENTICAL COPY in DER26-AMS and DER26-ECU.
 * Author: Mahad Faisal* (2026) */
#include "shared/diag/fpu_flags.h"

#include <stddef.h>

#define TASKS 16u
/* The scheduler pushes r4-r11 and the return code, then s16-s31 if the task used the
 * FPU; under them are the CPU's r0-r3, r12, lr, pc, xpsr, s0-s15 and FPSCR. */
#define RETURN_CODE  8u
#define NO_FPU       0x10u
#define FPSCR_PLACE  (9u + 16u + 8u + 16u)
#define FPSCR_ERRORS 0x7u       /* IOC, DZC, OFC: the same bits as RUN_FPU_* */

_Static_assert((RUN_FPU_INVALID | RUN_FPU_DIVIDE | RUN_FPU_OVERFLOW) == FPSCR_ERRORS, "FPSCR bits");

static const void *seen_task[TASKS];
static uint8_t seen[TASKS];

void fpu_flags_switch_out(const void *task, volatile uint32_t *top)
{
#if defined(ECU_LOGGER_CONTAINED) && ECU_LOGGER_CONTAINED
    return;     /* the registers are not on the stack with that kernel port */
#endif
    if((top[RETURN_CODE] & NO_FPU) != 0u) return;
    const uint32_t errors = top[FPSCR_PLACE] & FPSCR_ERRORS;
    if(errors == 0u) return;
    top[FPSCR_PLACE] &= ~FPSCR_ERRORS;
    for(uint32_t i = 0u; i < TASKS; i++)
    {
        if((seen_task[i] == task) || (seen_task[i] == NULL))
        {
            seen_task[i] = task;
            seen[i] |= (uint8_t)errors;
            return;
        }
    }
}

uint8_t fpu_flags_take(const void *task)
{
    for(uint32_t i = 0u; i < TASKS; i++)
    {
        if((seen_task[i] == task) && (task != NULL))
        {
            /* The scheduler may add one meanwhile. */
            return __atomic_exchange_n(&seen[i], 0u, __ATOMIC_RELAXED);
        }
    }
    return 0u;
}
