/* call_stack.c - see call_stack.h. IDENTICAL COPY in DER26-AMS and DER26-ECU.
 * Author: Mahad Faisal* (2026) */
#include "shared/diag/call_stack.h"

#include <stdbool.h>

#include "cm_backtrace.h"
#include "main.h"

#define OVERFLOW_BYTES 1024u    /* a stack that ran over is still that task's */

/* Public in the library but not in its header. */
size_t cm_backtrace_call_stack_any(uint32_t *buffer, size_t size, uint32_t sp,
                                   uint32_t stack_start_addr, uint32_t stack_size);

extern uint32_t _end[], _estack[];
/* Code copied to fast RAM, only with the bootloader's linker script. */
extern uint32_t _sitcm[] __attribute__((weak));
extern uint32_t _eitcm[] __attribute__((weak));

/* `place` follows a call: BL or BLX. CmBacktrace also takes BX, the end of most
 * functions, so a pointer to the function behind it would look like a call. */
static bool after_call(uint32_t place)
{
    const volatile uint16_t *const code = (const volatile uint16_t *)(uintptr_t)(place - 4u);
    const uint16_t first = code[0];
    const uint16_t second = code[1];
    return (((first & 0xF800u) == 0xF000u) && ((second & 0xF800u) == 0xF800u)) ||
           ((second & 0xFF80u) == 0x4780u);
}

/* CmBacktrace knows one code area, the flash. */
static bool in_fast_code(uint32_t value)
{
    return ((value & 1u) != 0u) && (value > ((uint32_t)(uintptr_t)_sitcm + 4u)) &&
           (value <= (uint32_t)(uintptr_t)_eitcm);
}

uint8_t call_stack_read(TaskHandle_t task, uint32_t sp, uint32_t *out, uint8_t size)
{
    uint32_t end = (uint32_t)(uintptr_t)_estack;
    uint32_t start = (uint32_t)(uintptr_t)_end;
    uint8_t found = 0u;
    if(sp == 0u)
    {
        sp = ((__get_CONTROL() & CONTROL_SPSEL_Msk) != 0u) ? __get_PSP() : __get_MSP();
    }
    if(task != NULL)
    {
        const StaticTask_t *const t = (const StaticTask_t *)task;
        const uint32_t low = (uint32_t)(uintptr_t)t->pxDummy6;       /* pxStack */
        const uint32_t high = (uint32_t)(uintptr_t)t->pxDummy8 + 4u; /* pxEndOfStack */
        if((sp >= (low - OVERFLOW_BYTES)) && (sp <= high) && (high <= end) && (low >= RAMDTCM_BASE))
        {
            start = low;
            end = high;
        }
    }
    if(sp < start) sp = start;
    cm_backtrace_init("", "", "");
    for(sp = (sp + 3u) & ~3u; (sp < end) && (found < size); sp += 4u)
    {
        const uint32_t value = *(const volatile uint32_t *)(uintptr_t)sp;
        uint32_t place = value - 1u;
        if((in_fast_code(value) || (cm_backtrace_call_stack_any(&place, 1u, sp, sp, 4u) != 0u)) &&
           after_call(place))
        {
            out[found++] = place;
        }
    }
    for(uint8_t i = found; i < size; i++) out[i] = 0u;
    return found;
}
