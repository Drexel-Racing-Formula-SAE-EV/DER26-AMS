/* startup.c. Author: Mahad Faisal* (2026) */
#include "mailbox.h"

extern uint32_t __bss_start__, __bss_end__, __stack_top;
extern int main(void);

volatile sil_mailbox_t sil_mailbox __attribute__((section(".sil_mailbox")));

__attribute__((noreturn)) void _exit(int code)
{
    sil_mailbox.status = code == 0 ? SIL_PASS : SIL_FAIL;
    for (;;) {
        __asm volatile ("wfi");
    }
}

__attribute__((noreturn)) void __assert_func(const char *file, int line,
                                            const char *function, const char *expression)
{
    (void)file;
    (void)function;
    (void)expression;
    sil_mailbox.failure_line = (uint32_t)line;
    _exit(1);
}

static void unhandled_exception(void)
{
    sil_mailbox.failure_line = UINT32_MAX;
    _exit(1);
}

void sil_reset(void)
{
    /* Enable the Cortex-M7 FPU. No STM32 peripheral clocks or pins are initialized. */
    volatile uint32_t *const cpacr = (volatile uint32_t *)0xE000ED88u;
    *cpacr |= 0x00F00000u;
    __asm volatile ("dsb\n\tisb" ::: "memory");
    for (uint32_t *word = &__bss_start__; word < &__bss_end__; ++word) {
        *word = 0u;
    }
    sil_mailbox.failure_line = 0u;
    sil_mailbox.authority_mask = 0u;
    sil_mailbox.status = SIL_RUNNING;
    _exit(main());
}

__attribute__((used, section(".isr_vector")))
const uintptr_t sil_vectors[16] = {
    (uintptr_t)&__stack_top,
    (uintptr_t)sil_reset,
    [2 ... 15] = (uintptr_t)unhandled_exception,
};
