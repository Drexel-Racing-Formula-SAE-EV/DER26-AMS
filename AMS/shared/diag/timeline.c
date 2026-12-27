/* timeline.c - see timeline.h. IDENTICAL COPY in DER26-AMS and DER26-ECU.
 * Author: Mahad Faisal* (2026) */
#include "shared/diag/timeline.h"

#include <stddef.h>
#include <string.h>

#include "main.h"

#define TIMELINE_STATE_LIVE   0x544C4C31u
#define TIMELINE_STATE_FROZEN 0x544C4631u

static timeline_t ring[2] __attribute__((section(".noinit"), aligned(32)));
static timeline_t *volatile live;
static char names[TIMELINE_TASKS][TIMELINE_NAME];
static uint8_t names_used;
static uint32_t board_number, image_crc;

static volatile uint32_t depth;
static uint32_t entered;
static timeline_irq_t irq;

/* The D-cache of the ECU: a reset would lose what only the cache holds. */
static void keep(const timeline_t *t)
{
    __DSB();
    if((SCB->CCR & SCB_CCR_DC_Msk) != 0u)
    {
        SCB_CleanDCache_by_Addr((uint32_t *)(uintptr_t)t, (int32_t)sizeof(*t));
    }
}

static void start(timeline_t *t)
{
    t->next = 0u;
    t->reason = 0u;
    t->board = (uint8_t)board_number;
    t->version = 1u;
    t->firmware_crc = image_crc;
    t->clock_hz = SystemCoreClock;
    t->reserved = 0u;
    memcpy(t->name, names, sizeof(names));
    t->state = TIMELINE_STATE_LIVE;
    __DMB();
    live = t;
}

void timeline_init(uint8_t board, uint32_t firmware_crc, bool crashed)
{
    board_number = board;
    image_crc = firmware_crc;
    live = NULL;
    for(uint32_t i = 0u; i < 2u; i++)
    {
        timeline_t *const t = &ring[i];
        const bool good = (t->board == board) && (t->version == 1u) && (t->next != 0u);
        if(good && crashed && (t->state == TIMELINE_STATE_LIVE))
        {
            t->reason = (uint8_t)TIMELINE_RESET;
            t->who = 0u;
            t->cycles = t->entry[(t->next - 1u) % TIMELINE_ENTRIES].cycles;
            t->uptime_ms = 0u;
            t->state = TIMELINE_STATE_FROZEN;
        }
        if(!good || (t->state != TIMELINE_STATE_FROZEN)) t->state = 0u;
    }
    for(uint32_t i = 0u; i < 2u; i++)
    {
        if(ring[i].state == 0u)
        {
            start(&ring[i]);
            break;
        }
    }
}

uint32_t timeline_task(const char *name)
{
    uint32_t i = 0u;
    while((i < names_used) && (strncmp(names[i], name, TIMELINE_NAME - 1u) != 0)) i++;
    if((i == names_used) && (i < TIMELINE_TASKS))
    {
        strncpy(names[i], name, TIMELINE_NAME - 1u);
        names_used++;
        if(live != NULL) memcpy(live->name, names, sizeof(names));
    }
    return i;
}

void timeline_add(uint32_t what, uint32_t who, uint32_t more)
{
    timeline_t *const t = live;
    if(t == NULL) return;
    /* An interrupt between the two lines takes the next place. */
    const uint32_t at = __atomic_fetch_add(&t->next, 1u, __ATOMIC_RELAXED);
    timeline_entry_t *const e = &t->entry[at % TIMELINE_ENTRIES];
    e->cycles = DWT->CYCCNT;
    e->what = (uint8_t)what;
    e->who = (uint8_t)who;
    e->more = (uint16_t)more;
}

/* An interrupt that breaks in between has left again before the next line runs. */
void timeline_irq_enter(void)
{
    timeline_add(TIMELINE_IRQ_IN, __get_IPSR(), 0u);
    if(depth == 0u) entered = DWT->CYCCNT;
    depth++;
}

void timeline_irq_exit(void)
{
    depth--;
    if(depth == 0u)
    {
        const uint32_t took = DWT->CYCCNT - entered;
        irq.cycles += took;
        irq.count++;
        if(took > irq.longest) irq.longest = took;
    }
    timeline_add(TIMELINE_IRQ_OUT, __get_IPSR(), 0u);
}

timeline_irq_t timeline_irq_time(void) { return irq; }

bool timeline_freeze(timeline_reason_t reason, uint8_t who)
{
    /* A crash is kept in any case: then nothing is recorded until one is saved. */
    if((reason == TIMELINE_EVENT) && (timeline_frozen() != NULL)) return false;
    timeline_t *const t = __atomic_exchange_n(&live, NULL, __ATOMIC_ACQ_REL);
    if(t == NULL) return false;
    t->cycles = DWT->CYCCNT;
    t->uptime_ms = HAL_GetTick();
    t->reason = (uint8_t)reason;
    t->who = who;
    t->state = TIMELINE_STATE_FROZEN;
    keep(t);
    timeline_t *const other = (t == &ring[0]) ? &ring[1] : &ring[0];
    if(other->state != TIMELINE_STATE_FROZEN) start(other);
    return true;
}

const timeline_t *timeline_frozen(void)
{
    for(uint32_t i = 0u; i < 2u; i++)
    {
        if(ring[i].state == TIMELINE_STATE_FROZEN) return &ring[i];
    }
    return NULL;
}

void timeline_release(void)
{
    timeline_t *const t = (timeline_t *)(uintptr_t)timeline_frozen();
    if(t == NULL) return;
    t->state = 0u;
    keep(t);
    if(live == NULL) start(t);
}
