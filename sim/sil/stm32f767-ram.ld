/* Simulation image. Every loadable byte must reside in the STM32 SRAM range.
 * Author: Mahad Faisal* (2026) */
ENTRY(sil_reset)

MEMORY
{
    MAILBOX (rw)  : ORIGIN = 0x20000000, LENGTH = 4K
    RAM     (rwx) : ORIGIN = 0x20001000, LENGTH = 508K
}

PHDRS
{
    mailbox PT_LOAD FLAGS(6);
    code PT_LOAD FLAGS(5);
    data PT_LOAD FLAGS(6);
}

SECTIONS
{
    .sil_mailbox (NOLOAD) : { KEEP(*(.sil_mailbox)) } > MAILBOX :mailbox
    .isr_vector : { KEEP(*(.isr_vector)) } > RAM :code
    .text : { *(.text .text.*) *(.rodata .rodata.*) } > RAM :code
    .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } > RAM :code
    .ARM.exidx :
    {
        __exidx_start = .;
        *(.ARM.exidx* .gnu.linkonce.armexidx.*)
        __exidx_end = .;
    } > RAM :code
    .data : { *(.data .data.*) } > RAM :data
    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        __bss_start__ = .;
        *(.bss .bss.* COMMON)
        . = ALIGN(4);
        __bss_end__ = .;
    } > RAM :data
    end = __bss_end__;
    __stack_top = ORIGIN(RAM) + LENGTH(RAM);
    ASSERT(__bss_end__ <= __stack_top - 32K, "SIL requires 32 KiB of stack")
}
