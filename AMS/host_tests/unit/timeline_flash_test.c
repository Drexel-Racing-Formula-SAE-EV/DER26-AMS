/* timeline_flash_test.c - timelines in the AMS's flash: power-off half way, all places
 * full, BMS_OK high. Author: Mahad Faisal* (2026) */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>

#define __STM32F7xx_H
#define AMS_CAN_BOOT 1
typedef struct { uint32_t CR, SR, KEYR, OPTCR; } flash_t;
static flash_t regs = { .CR = 1u << 31, .OPTCR = 1u << 29 };
static struct { uint32_t KR; } iwdg;
#define IWDG (&iwdg)
#define FLASH_CR_PG 1u
#define FLASH_CR_SER 2u
#define FLASH_CR_SNB_Pos 3u
#define FLASH_CR_PSIZE_1 0x200u
#define FLASH_CR_STRT 0x10000u
#define FLASH_CR_LOCK (1u << 31)
#define FLASH_SR_EOP 1u
#define FLASH_SR_OPERR 2u
#define FLASH_SR_WRPERR 0x10u
#define FLASH_SR_PGAERR 0x20u
#define FLASH_SR_PGPERR 0x40u
#define FLASH_SR_ERSERR 0x80u
#define FLASH_SR_BSY 0x10000u
#define FLASH_OPTCR_nDBANK (1u << 29)
#define __DSB() ((void)0)
static int nested;
#define taskENTER_CRITICAL() ((void)nested++)
#define taskEXIT_CRITICAL() ((void)nested--)
static unsigned erases;
static uint32_t erased_sector;
/* Every look at the registers lets the flash work. */
static flash_t *flash(void)
{
    if(regs.SR == 0xF3u) regs.SR = 0u;      /* a 1 clears a flag */
    if((regs.CR & FLASH_CR_STRT) != 0u)
    {
        assert((regs.CR & FLASH_CR_SER) != 0u);
        erases++;
        erased_sector = (regs.CR >> 3u) & 31u;
        memset((void *)0x08180000, 0xFF, 0x40000u);
        regs.CR &= ~FLASH_CR_STRT;
    }
    return &regs;
}
#define FLASH (flash())

#include "../../app/update/timeline_flash.c"

static timeline_t line;
static bool waits;
const timeline_t *timeline_frozen(void) { return waits ? &line : NULL; }
void timeline_release(void) { waits = false; }

static void make(uint8_t seed)
{
    for(size_t i = 0u; i < sizeof(line); i++) ((uint8_t *)&line)[i] = (uint8_t)(seed + i + (i >> 8u));
    waits = true;
}
static bool same(uint32_t number) { return memcmp((const void *)(uintptr_t)address(number), &line, sizeof(line)) == 0; }

int main(void)
{
    assert(mmap((void *)0x08180000, 0x40000u, PROT_READ | PROT_WRITE,
                MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0) == (void *)0x08180000);
    memset((void *)0x08180000, 0xFF, 0x40000u);
    assert(TIMELINE_FLASH_PLACES == 15u);

    make(1u); timeline_flash_start();       /* a crash: saved at the next start */
    assert(!waits && same(0u) && place == 1u && (regs.CR & FLASH_CR_LOCK) != 0u);

    make(2u);                               /* BMS_OK dropped: some words at a time */
    timeline_flash_poll(true);
    assert(is_blank(1u));                   /* not while it is high */
    unsigned polls = 0u;
    while(waits) { timeline_flash_poll(false); polls++; assert(nested == 0); if(polls == 10u) timeline_flash_poll(true); }
    assert(same(1u) && polls == ((WORDS + WORDS_PER_POLL - 1u) / WORDS_PER_POLL));

    make(3u);                               /* the power goes off half way */
    for(unsigned i = 0u; i < 5u; i++) timeline_flash_poll(false);
    assert(waits && *address(2u) == UINT32_MAX && !is_blank(2u));
    waits = false; written = 0u;
    timeline_flash_start();
    assert(place == 3u && erases == 0u);
    make(4u); timeline_flash_start(); assert(same(3u));

    for(uint8_t n = 5u; waits || (place < 15u); n++) { make(n); timeline_flash_start(); assert(same(place - 1u)); }
    assert(erases == 0u);
    make(77u); timeline_flash_poll(false);  /* full: waits for the next start */
    assert(waits);
    timeline_flash_start();
    assert(erases == 1u && erased_sector == 10u && !waits && same(0u) && is_blank(1u));
    regs.OPTCR = 0u;                        /* two banks */
    place = TIMELINE_FLASH_PLACES; memset((void *)0x08180000, 0, 0x40000u);
    timeline_flash_start();
    assert(erases == 3u && erased_sector == 0x19u && place == 0u);
    puts("PASS timelines in the flash: crash, BMS_OK, power-off half way, all places full");
    return 0;
}
