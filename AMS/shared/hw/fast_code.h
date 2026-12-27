/* fast_code.h - critical code in the 16 KB zero-wait ITCM (IDENTICAL COPY in both
 * repos). The linker script lists the functions; this copies them there from
 * SystemInit(), before anything on the list can run, and write-protects them.
 * The first 256 bytes stay ordinary zeroed RAM, so address 0 behaves as before.
 * Author: Mahad Faisal* (2026) */
#ifndef FAST_CODE_H
#define FAST_CODE_H
#include "stm32f7xx.h"

static inline void fast_code_load(void)
{
#ifdef FAST_CODE_ITCM
    extern uint32_t _sitcm, _eitcm, _siitcm;
    volatile uint32_t *to = (volatile uint32_t *)0u;
    __asm volatile("" : "+r"(to)); /* address 0 is a real address here */
    for(uint32_t i = 0u; i < 64u; i++)
    {
        to[i] = 0u;
    }
    const uint32_t *from = &_siitcm;
    for(to = &_sitcm; to < (volatile uint32_t *)&_eitcm;)
    {
        *to++ = *from++;
    }
    __DSB();
    MPU->CTRL = 0u;
    MPU->RNR = 0u; /* ITCM: read-only, executable */
    MPU->RBAR = 0u;
    MPU->RASR = (6u << MPU_RASR_AP_Pos) | MPU_RASR_C_Msk | (13u << MPU_RASR_SIZE_Pos) | MPU_RASR_ENABLE_Msk;
    MPU->RNR = 1u; /* higher number wins: 0x000-0x0FF read/write data */
    MPU->RBAR = 0u;
    MPU->RASR = MPU_RASR_XN_Msk | (3u << MPU_RASR_AP_Pos) | MPU_RASR_C_Msk | (7u << MPU_RASR_SIZE_Pos) | MPU_RASR_ENABLE_Msk;
    MPU->CTRL = MPU_CTRL_PRIVDEFENA_Msk | MPU_CTRL_ENABLE_Msk;
    __DSB();
    __ISB();
#endif
}
#endif
