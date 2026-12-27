/*
 * crash_flash.c - erase and program the crash log. See crash_log.h.
 * IDENTICAL COPY in DER26-AMS and DER26-ECU.
 *
 * Start-up only: the core stalls while the flash works, up to 1 s per sector.
 * Author: Mahad Faisal* (2026)
 */
#include "shared/log/crash_log.h"

#include <stddef.h>

#if (defined(AMS_CAN_BOOT) && AMS_CAN_BOOT) || (defined(ECU_USB_BOOT) && ECU_USB_BOOT)
#include "shared/boot/dfu_shared.h"
#include "stm32f7xx.h"

#define FLASH_ERRORS (FLASH_SR_OPERR | FLASH_SR_WRPERR | FLASH_SR_PGAERR | \
                      FLASH_SR_PGPERR | FLASH_SR_ERSERR)

/* Feeding a watchdog that is not running does nothing. */
static bool wait_done(void)
{
    while((FLASH->SR & FLASH_SR_BSY) != 0u)
    {
        IWDG->KR = 0xAAAAu;
    }
    IWDG->KR = 0xAAAAu;
    const bool ok = (FLASH->SR & FLASH_ERRORS) == 0u;
    FLASH->SR = FLASH_ERRORS | FLASH_SR_EOP;
    return ok;
}

static void unlock(void)
{
    if((FLASH->CR & FLASH_CR_LOCK) != 0u)
    {
        FLASH->KEYR = 0x45670123u;
        FLASH->KEYR = 0xCDEF89ABu;
    }
    (void)wait_done(); /* drop flags left by an earlier operation */
}

static void lock(void)
{
    FLASH->CR = FLASH_CR_LOCK;
    if((SCB->CCR & SCB_CCR_DC_Msk) != 0u)
    {
        SCB_InvalidateDCache_by_Addr((uint32_t *)CRASH_LOG_BASE, (int32_t)CRASH_LOG_SIZE);
    }
}

static bool in_log(uint32_t address, uint32_t length)
{
    return (address >= CRASH_LOG_BASE) && (length <= CRASH_LOG_SIZE) &&
           ((address - CRASH_LOG_BASE) <= (CRASH_LOG_SIZE - length));
}

static bool flash_erase(uint32_t address, uint32_t length)
{
    /* One bank: the 32K sectors 2 and 3. Two banks: the 64K sector 4. */
    const bool dual = (FLASH->OPTCR & FLASH_OPTCR_nDBANK) == 0u;
    const uint32_t first = dual ? 4u : 2u;
    const uint32_t last = dual ? 4u : 3u;
    bool ok = (address == CRASH_LOG_BASE) && (length == CRASH_LOG_SIZE);
    unlock();
    for(uint32_t sector = first; ok && (sector <= last); sector++)
    {
        FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_SER | (sector << FLASH_CR_SNB_Pos);
        FLASH->CR |= FLASH_CR_STRT;
        __DSB();
        ok = wait_done();
    }
    lock();
    return ok;
}

static bool flash_program(uint32_t address, const uint32_t *words, uint32_t count)
{
    volatile uint32_t *target = (volatile uint32_t *)(uintptr_t)address;
    bool ok = in_log(address, count * 4u);
    unlock();
    while(ok && (count-- != 0u))
    {
        FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_PG;
        *target++ = *words++;
        __DSB();
        ok = wait_done();
    }
    lock();
    return ok;
}

static const uint8_t *flash_map(uint32_t address) { return (const uint8_t *)(uintptr_t)address; }

const crash_flash_t *crash_flash(void)
{
    static const crash_flash_t flash = { flash_map, flash_erase, flash_program };
    return &flash;
}
uint32_t crash_image_crc(void)
{
    return ((const dfu_header_t *)DFU_APP_SLOT)->payload_crc;
}
#else
const crash_flash_t *crash_flash(void) { return NULL; }
uint32_t crash_image_crc(void) { return 0u; }
#endif
