/*
 * mps2_an500.c - start-up, clock and output on QEMU's mps2-an500 (Cortex-M7).
 * IDENTICAL COPY in both repos. Author: Mahad Faisal* (2026)
 */
#include <string.h>

#include "kernel_test.h"

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
uint32_t SystemCoreClock = 25000000u;
const uint8_t AHBPrescTable[16], APBPrescTable[8];

/* CMSDK timer 0 counts down with the 25 MHz of the CPU. */
#define TIMER ((volatile uint32_t *)0x40000000u) /* CTRL, VALUE, RELOAD */
kernel_test_clock_t *kernel_test_clock(void)
{
    static kernel_test_clock_t clock;
    clock.CYCCNT = ~TIMER[1];
    return &clock;
}
__attribute__((weak)) uint32_t HAL_GetTick(void) { return xTaskGetTickCountFromISR(); }

static int semihost(int operation, const void *argument)
{
    register int r0 __asm("r0") = operation;
    register const void *r1 __asm("r1") = argument;
    __asm volatile("bkpt 0xAB" : "+r"(r0) : "r"(r1) : "memory");
    return r0;
}
void print(const char *text) { (void)semihost(4, text); }
void print_number(const char *name, uint32_t number)
{
    char text[12], *p = &text[11];
    *p = '\0';
    do { *--p = (char)('0' + (number % 10u)); number /= 10u; } while(number != 0u);
    print(name); print(p); print("\n");
}
void save_file(const char *name, const void *data, uint32_t size)
{
    const uint32_t open[3] = {(uint32_t)name, 5u /* wb */, (uint32_t)strlen(name)};
    const int file = semihost(1, open);
    const uint32_t write[3] = {(uint32_t)file, (uint32_t)data, size};
    CHECK((file >= 0) && (semihost(5, write) == 0));
    const uint32_t close[1] = {(uint32_t)file};
    (void)semihost(2, close);
}
void finish(int code)
{
    const uint32_t exit[2] = {0x20026u, (uint32_t)code};
    for(;;) (void)semihost(0x20, exit);
}
void kernel_test_fail(const char *file, int line, const char *what)
{
    print("FAIL "); print(file); print_number(":", (uint32_t)line); print("  "); print(what); print("\n");
    finish(1);
}

/* newlib asks for them. */
int _close(int file) { (void)file; return -1; }
int _lseek(int file, int offset, int how) { (void)file; (void)offset; (void)how; return -1; }
int _read(int file, char *to, int size) { (void)file; (void)to; (void)size; return -1; }
int _write(int file, const char *from, int size) { (void)file; (void)from; return size; }
int _kill(int process, int signal) { (void)process; (void)signal; return -1; }
int _getpid(void) { return 1; }
int _isatty(int file) { (void)file; return 0; }
int _fstat(int file, void *out) { (void)file; (void)out; return -1; }
void _exit(int code) { finish(code); }

void work_ms(uint32_t ms)
{
    /* An interrupted task must not count the time of others: the loop is the measure. */
    for(volatile uint32_t i = ms * 1000u; i != 0u; i--) {}
}

/* configASSERT() of the boards. */
void ecu_force_safe_outputs(void) {}
void ecu_crash_assert(uint32_t line) { kernel_test_fail("configASSERT, kernel line", (int)line, ""); }
void ams_rtos_assert_failed(const char *file, int line) { kernel_test_fail(file, line, "configASSERT"); }
void vApplicationStackOverflowHook(TaskHandle_t task, char *name) { (void)task; kernel_test_fail(name, 0, "stack overflow"); }
void vApplicationMallocFailedHook(void) { kernel_test_fail("heap", 0, "empty"); }
void vApplicationIdleHook(void) {}
void vApplicationTickHook(void) {}

__attribute__((weak)) void fault_handler(void) { kernel_test_fail("fault", 0, "HardFault, MemManage, BusFault or UsageFault"); }
__attribute__((weak, alias("fault_handler"))) void MemManage_Handler(void);
__attribute__((weak, alias("fault_handler"))) void BusFault_Handler(void);
__attribute__((weak, alias("fault_handler"))) void UsageFault_Handler(void);
void SVC_Handler(void);
void PendSV_Handler(void);
void SysTick_Handler(void);
__attribute__((weak)) void test_irq_low(void) {}
__attribute__((weak)) void test_irq_high(void) {}

void Reset_Handler(void)
{
    memcpy(&_sdata, &_sidata, (size_t)((char *)&_edata - (char *)&_sdata));
    memset(&_sbss, 0, (size_t)((char *)&_ebss - (char *)&_sbss));
    SCB->CPACR |= 0xFu << 20u;
    __DSB(); __ISB();
    TIMER[2] = UINT32_MAX;
    TIMER[1] = UINT32_MAX;
    TIMER[0] = 1u;
    run_tests();
    vTaskStartScheduler();
    kernel_test_fail("scheduler", 0, "did not start");
}

/* Interrupts 30 and 31 are free on this board. */
#define LOW_IRQ  30
#define HIGH_IRQ 31
__attribute__((section(".isr_vector"), used)) void (*const vectors[16 + 32])(void) = {
    [0] = (void (*)(void))&_estack, [1] = Reset_Handler,
    [3] = fault_handler, [4] = MemManage_Handler, [5] = BusFault_Handler, [6] = UsageFault_Handler,
    [11] = SVC_Handler, [14] = PendSV_Handler, [15] = SysTick_Handler,
    [16 + LOW_IRQ] = test_irq_low, [16 + HIGH_IRQ] = test_irq_high,
};
