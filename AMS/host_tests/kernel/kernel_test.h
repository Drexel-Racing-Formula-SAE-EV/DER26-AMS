/* kernel_test.h - what the tests on the emulated Cortex-M7 share. IDENTICAL COPY in both
 * repos. Author: Mahad Faisal* (2026) */
#ifndef KERNEL_TEST_H
#define KERNEL_TEST_H
#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "main.h"
#include "task.h"

#define CHECK(x) do { if(!(x)) kernel_test_fail(__FILE__, __LINE__, #x); } while(0)
void kernel_test_fail(const char *file, int line, const char *what);
void print(const char *text);
void print_number(const char *name, uint32_t number);
void save_file(const char *name, const void *data, uint32_t size);
void finish(int code) __attribute__((noreturn));
void work_ms(uint32_t ms);              /* processor time, not sleep */
void run_tests(void);                   /* before the scheduler */
#endif
