/* timeline_flash.c - see timeline_flash.h. Author: Mahad Faisal* (2026) */
#include "app/update/timeline_flash.h"

#include <stddef.h>

#include "FreeRTOS.h"
#include "shared/diag/timeline.h"
#include "stm32f7xx.h"
#include "task.h"

#if defined(AMS_CAN_BOOT) && AMS_CAN_BOOT
_Static_assert(sizeof(timeline_t) <= TIMELINE_FLASH_PLACE, "a timeline must fit its place");

#define WORDS         (sizeof(timeline_t) / 4u)
#define WORDS_PER_POLL 64u
#define FLASH_ERRORS (FLASH_SR_OPERR | FLASH_SR_WRPERR | FLASH_SR_PGAERR | \
                      FLASH_SR_PGPERR | FLASH_SR_ERSERR)

static uint32_t place;          /* TIMELINE_FLASH_PLACES: full */
static uint32_t written;        /* words of the current timeline */

static const volatile uint32_t *address(uint32_t number)
{
    return (const volatile uint32_t *)(uintptr_t)(TIMELINE_FLASH_BASE + (number * TIMELINE_FLASH_PLACE));
}

static bool is_blank(uint32_t number)
{
    const volatile uint32_t *const at = address(number);
    for(uint32_t i = 0u; i < WORDS; i++)
    {
        if(at[i] != UINT32_MAX) return false;
    }
    return true;
}

/* A place that a power-off left half written counts as used. */
static void find_place(void)
{
    place = 0u;
    while((place < TIMELINE_FLASH_PLACES) && !is_blank(place)) place++;
}

static bool wait_done(void)
{
    while((FLASH->SR & FLASH_SR_BSY) != 0u)
    {
        IWDG->KR = 0xAAAAu;     /* does nothing before the watchdog runs */
    }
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
}

static void erase_all(void)
{
    /* One bank: the 256K sector 10. Two banks: the 128K sectors 20 and 21. */
    const bool dual = (FLASH->OPTCR & FLASH_OPTCR_nDBANK) == 0u;
    const uint32_t first = dual ? 0x18u : 10u;
    const uint32_t last = dual ? 0x19u : 10u;
    unlock();
    (void)wait_done();
    for(uint32_t sector = first; sector <= last; sector++)
    {
        FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_SER | (sector << FLASH_CR_SNB_Pos);
        FLASH->CR |= FLASH_CR_STRT;
        __DSB();
        if(!wait_done()) break;
    }
    FLASH->CR = FLASH_CR_LOCK;
}

/* The state word comes last: without it nobody takes the place for a timeline. */
static bool write_next(const timeline_t *t)
{
    const uint32_t i = (written + 1u) % WORDS;
    volatile uint32_t *const target = (volatile uint32_t *)(uintptr_t)address(place) + i;
    const uint32_t word = ((const uint32_t *)t)[i];
    unlock();
    FLASH->SR = FLASH_ERRORS | FLASH_SR_EOP;
    FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_PG;
    *target = word;
    __DSB();
    while((FLASH->SR & FLASH_SR_BSY) != 0u) {}
    const bool ok = ((FLASH->SR & FLASH_ERRORS) == 0u) && (*target == word);
    FLASH->SR = FLASH_ERRORS | FLASH_SR_EOP;
    FLASH->CR = FLASH_CR_LOCK;
    written++;
    if(ok && (written < WORDS)) return true;
    /* The places behind the first blank one are blank. */
    written = 0u;
    place++;
    if(ok) timeline_release();
    return false;
}

void timeline_flash_start(void)
{
    find_place();
    if(place >= TIMELINE_FLASH_PLACES)
    {
        erase_all();
        find_place();
    }
    const timeline_t *t;
    while((place < TIMELINE_FLASH_PLACES) && ((t = timeline_frozen()) != NULL))
    {
        while(write_next(t)) IWDG->KR = 0xAAAAu;
    }
}

void timeline_flash_poll(bool bms_ok)
{
    const timeline_t *const t = timeline_frozen();
    if(bms_ok || (t == NULL) || (place >= TIMELINE_FLASH_PLACES)) return;
    for(uint32_t i = 0u; i < WORDS_PER_POLL; i++)
    {
        /* The command line and the update use the same registers. */
        taskENTER_CRITICAL();
        const bool more = write_next(t);
        taskEXIT_CRITICAL();
        if(!more) return;
    }
}
#else
void timeline_flash_start(void) {}
void timeline_flash_poll(bool bms_ok) { (void)bms_ok; }
#endif
