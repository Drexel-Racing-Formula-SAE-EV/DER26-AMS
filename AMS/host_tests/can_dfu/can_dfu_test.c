/* Bootloader + ECU sender co-simulation: frame loss, power loss at every
 * flash operation, failing flash, rollback, early crashes, event log, serial framing, wrong images; single-
 * and dual-bank layouts. Author: Mahad Faisal* (2026) */
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "boot_core.h"
#include "dfu_link.h"
#include "app/update/dfu_sender.h"

#define FLASH_SIZE 0x200000u
#define PAY_OLD 5000u
#define PAY_NEW 7004u
static uint32_t flash_words[FLASH_SIZE / 4u];
#define flash ((uint8_t *)flash_words)
static bool dual_bank;
static boot_core_t core;
static jmp_buf power_lost;
static long ops, fail_at = -1;
static uint32_t now, loss_permille;
static bool powered, app_running, app_has_boot = true, app_hung;
static uint32_t broken_at = UINT32_MAX, writes; /* flash address that no longer takes data */
static uint32_t early;                           /* the RAM record */
static uint32_t fails, checks;
static struct { uint32_t id; uint8_t d[8]; } q[64];
static unsigned qh, qt;
#define CHECK(c) do { checks++; if(!(c)) { fails++; printf("FAIL line %d: %s\n", __LINE__, #c); } } while(0)

static void sector(uint32_t off, uint32_t *start, uint32_t *size)
{
    const uint32_t bank = dual_bank ? (off & 0x100000u) : 0u, o = off - bank;
    const uint32_t small = dual_bank ? 0x4000u : 0x8000u;
    if(o < 4u * small) { *size = small; *start = bank + (o / small) * small; }
    else if(o < 8u * small) { *size = 4u * small; *start = bank + 4u * small; }
    else { *size = 8u * small; *start = bank + (o / *size) * *size; }
}
static void op(uint8_t *p, uint32_t n)
{
    if(ops++ == fail_at) { for(uint32_t i = 0; i < n; i++) p[i] &= (uint8_t)rand(); longjmp(power_lost, 1); }
}
static bool f_erase(uint32_t a, uint32_t len)
{
    uint32_t off = a - 0x08000000u, end = off + len, s, z;
    while(off < end)
    {
        sector(off, &s, &z);
        if(s != off && off == a - 0x08000000u) { printf("erase start not on a sector\n"); fails++; }
        if(s < 0x8000u) { printf("bootloader erased\n"); fails++; }
        op(flash + s, z);
        memset(flash + s, 0xFF, z);
        off = s + z;
    }
    return true;
}
static bool f_program(uint32_t a, const uint32_t *w, uint32_t n)
{
    for(uint32_t i = 0; i < n; i++)
    {
        uint32_t *p = &flash_words[(a - 0x08000000u) / 4u + i];
        if(a + 4u * i == broken_at) { writes++; return false; }
        /* only erased words, or clearing to zero */
        if(*p != UINT32_MAX && w[i] != 0u) { printf("reprogram %08x\n", a + 4 * i); fails++; return false; }
        op((uint8_t *)p, 4);
        *p &= w[i];
    }
    return true;
}
static const uint8_t *f_map(uint32_t a) { return flash + (a - 0x08000000u); }
static bool lost(void) { return (uint32_t)(rand() % 1000) < loss_permille; }
static void push(uint32_t id, const uint8_t *d) { q[qh % 64].id = id; memcpy(q[qh % 64].d, d, 8); qh++; }
static void f_reply(const uint8_t d[8]) { if(!lost()) push(DFU_CAN_ID_REPLY, d); }
static const boot_io_t bio = {f_erase, f_program, f_map, f_reply};

static bool power_up(void) { boot_core_init(&core, &bio, DFU_BOARD_AMS); app_running = false; powered = true; return true; }
static bool crashed;
static void start_app(void) { early = crashed ? early + 1u : 0u; core.early_crashes = early; app_running = boot_core_select(&core, crashed); }
static const dfu_log_entry_t *last_event(void) { return dfu_log_last(flash + 0x8000u, NULL); }
static void confirm(void) { flash_words[(DFU_APP_SLOT - 0x08000000u + DFU_CONFIRM_OFFSET) / 4u] = 0u; }

static bool s_send(uint32_t id, const uint8_t d[8])
{
    if(!powered) return false;
    if(lost()) return true;
    if(app_running)
    {
        if(id == DFU_CAN_ID_CMD && app_has_boot && (d[0] == DFU_CMD_RESCUE || (d[0] == DFU_CMD_ENTER && !app_hung)))
        { boot_core_init(&core, &bio, DFU_BOARD_AMS); core.session = true; app_running = false; }
        else { static unsigned k; if((k++ % 10u) == 0u) { const uint8_t hb[8] = {0}; push(0x690u, hb); } }
        return true;
    }
    if(setjmp(power_lost)) { powered = false; return false; }
    boot_core_on_frame(&core, id, d);
    if(core.run_requested) { power_up(); crashed = false; start_app(); }
    return true;
}
static bool s_recv(uint32_t *id, uint8_t d[8], uint32_t t)
{
    if(qh == qt) { now += t; return false; }
    *id = q[qt % 64].id; memcpy(d, q[qt % 64].d, 8); qt++; return true;
}
static uint32_t s_now(void) { return now; }
static void s_prog(const char *s, uint32_t p) { (void)s; (void)p; }
static const dfu_sender_io_t sio = {s_send, s_recv, s_now, s_prog};

static uint32_t img_words[2][0x2000]; 
static uint16_t profile = 3u | DFU_PROFILE_HEALTHY_MARK;
static uint8_t *make(int which, uint32_t payload, uint16_t board)
{
    uint8_t *b = (uint8_t *)img_words[which];
    memset(b, 0xFF, sizeof(img_words[which]));
    for(uint32_t i = 0; i < payload; i++) b[DFU_HEADER_SIZE + i] = (uint8_t)(rand());
    dfu_put32(b + DFU_HEADER_SIZE, 0x2007F000u);
    dfu_put32(b + DFU_HEADER_SIZE + 4u, DFU_APP_VECTORS + 0x201u);
    dfu_header_t h = {DFU_IMAGE_MAGIC, 1, board, DFU_APP_VECTORS, payload, 0, 60, profile, "test", 0};
    h.payload_crc = dfu_crc32(0, b + DFU_HEADER_SIZE, payload);
    h.header_crc = dfu_crc32(0, &h, offsetof(dfu_header_t, header_crc));
    memcpy(b, &h, sizeof(h));
    return b;
}
static void factory(const uint8_t *old)
{
    memset(flash, 0xFF, FLASH_SIZE);
    memcpy(flash + 0x20000u, old, DFU_HEADER_SIZE + PAY_OLD);
    confirm(); ops = 0; fail_at = -1; crashed = false; broken_at = UINT32_MAX; loss_permille = 0; app_hung = false; app_has_boot = true; qh = qt = 0;
    power_up(); start_app();
}
static bool runs(const uint8_t *img, uint32_t pay) { return app_running && !memcmp(flash + 0x20000u, img, 64) && !memcmp(flash + 0x20200u, img + DFU_HEADER_SIZE, pay); }
static dfu_result_t update(const uint8_t *img) { qh = qt = 0; return dfu_sender_run(&sio, img, 0x690u, false); }
/* power back on, surviving nothing but flash */
static void reboot(void) { fail_at = -1; power_up(); crashed = false; start_app(); }
static void crash(void) { fail_at = -1; power_up(); crashed = true; start_app(); }

int main(void)
{
    const uint8_t check[] = "123456789";
    CHECK(dfu_crc32(0, check, 9) == 0xCBF43926u);
    for(int mode = 0; mode < 2; mode++)
    {
        dual_bank = mode;
        uint8_t *old = make(0, PAY_OLD, DFU_BOARD_AMS), *new = make(1, PAY_NEW, DFU_BOARD_AMS);
        factory(old); CHECK(runs(old, PAY_OLD));
        CHECK(update(new) == DFU_OK); CHECK(runs(new, PAY_NEW));
        const long total = ops;
        /* rollback: never confirmed. First start happened after the install. */
        CHECK(last_event()->event == DFU_EVENT_INSTALLED);
        for(int i = 0; i < 10; i++) { reboot(); CHECK(runs(new, PAY_NEW)); } /* power-ups are free */
        crash(); CHECK(runs(new, PAY_NEW)); crash(); CHECK(runs(new, PAY_NEW));
        crash(); CHECK(runs(old, PAY_OLD)); crash(); CHECK(runs(old, PAY_OLD));
        CHECK(last_event()->event == DFU_EVENT_ROLLED_BACK);
        CHECK(last_event()->from_crc == ((const dfu_header_t *)(const void *)new)->payload_crc);
        /* a confirmed image survives any number of crashes later in a drive */
        CHECK(update(new) == DFU_OK); confirm();
        for(int i = 0; i < 8; i++) { early = DFU_RAN_HEALTHY; crash(); }
        CHECK(runs(new, PAY_NEW));
        /* two early ones, a healthy run or a power-up in between */
        for(int i = 0; i < 8; i++) { crash(); crash(); if(i & 1) reboot(); else early = DFU_RAN_HEALTHY, crash(); }
        CHECK(runs(new, PAY_NEW));
        /* three in a row right after the start bring the backup back, once */
        crash(); crash(); CHECK(runs(new, PAY_NEW)); crash(); CHECK(runs(old, PAY_OLD));
        CHECK(last_event()->event == DFU_EVENT_ROLLED_BACK);
        ops = 0; for(int i = 0; i < 20; i++) crash();
        CHECK(runs(old, PAY_OLD)); CHECK(ops == 0);
        /* an image from before the mark existed is never judged by it */
        profile = 3u; new = make(1, PAY_NEW, DFU_BOARD_AMS); profile |= DFU_PROFILE_HEALTHY_MARK;
        CHECK(update(new) == DFU_OK); confirm();
        for(int i = 0; i < 8; i++) crash();
        CHECK(runs(new, PAY_NEW)); new = make(1, PAY_NEW, DFU_BOARD_AMS);
        /* first install: the backup is the same image, so there is nothing to change to */
        factory(old); memcpy(flash + 0x80000u, flash + 0x20000u, DFU_HEADER_SIZE + PAY_OLD);
        ops = 0; for(int i = 0; i < 20; i++) crash();
        CHECK(runs(old, PAY_OLD)); CHECK(ops == 0);
        memset(flash + 0x20000u, 0, 64); reboot(); CHECK(runs(old, PAY_OLD));      /* damaged: repaired */
        CHECK(last_event()->event == DFU_EVENT_REPAIRED);
        /* flash that no longer takes data: three tries, then it only listens */
        memset(flash + 0x20000u, 0, 64); broken_at = DFU_APP_SLOT + 0x400u; writes = 0u;
        reboot(); CHECK(!app_running);
        for(int i = 0; i < 1000; i++) start_app();
        CHECK(!app_running); CHECK(writes == DFU_MAX_COPY_FAILURES);
        broken_at = UINT32_MAX; CHECK(update(new) == DFU_OK); CHECK(runs(new, PAY_NEW));
        /* unconfirmed app does not overwrite the good backup */
        factory(old); CHECK(update(new) == DFU_OK); CHECK(update(new) == DFU_OK);
        for(int i = 0; i < 4; i++) crash();
        CHECK(runs(old, PAY_OLD));
        /* power loss at every flash operation */
        long bad = 0;
        for(long n = 0; n < total; n++)
        {
            factory(old); ops = 0; fail_at = n;
            (void)update(new);
            if(powered) { if(!runs(new, PAY_NEW)) bad++; continue; }
            reboot();
            if(!runs(old, PAY_OLD) && !runs(new, PAY_NEW)) bad++;
            if(update(new) != DFU_OK || !runs(new, PAY_NEW)) bad++;
        }
        CHECK(bad == 0);
        /* second power loss during the repair, and power loss during rollback */
        for(int k = 0; k < 3000; k++)
        {
            factory(old); ops = 0; fail_at = rand() % total;
            (void)update(new);
            for(int j = 0; j < 4; j++)
            {
                ops = 0; fail_at = rand() % 3000;
                if(!setjmp(power_lost)) { power_up(); crashed = true; start_app(); }
            }
            reboot();
            if(!runs(old, PAY_OLD) && !runs(new, PAY_NEW)) bad++;
        }
        CHECK(bad == 0);
        /* power loss at every step of a rollback after early crashes */
        static long at; bool whole = false;
        for(at = 0; !whole; at++)
        {
            factory(old); (void)update(new); confirm(); crash(); crash(); ops = 0;
            if(!setjmp(power_lost)) { power_up(); crashed = true; fail_at = at; start_app(); }
            whole = ops <= at;
            reboot(); if(!runs(old, PAY_OLD) && !runs(new, PAY_NEW)) bad++;
        }
        CHECK(bad == 0); CHECK(at > 1000);
        /* lossy bus */
        for(int k = 0; k < 200; k++)
        {
            factory(old); loss_permille = (uint32_t)(k % 151);
            if(update(new) != DFU_OK || !runs(new, PAY_NEW)) bad++;
        }
        CHECK(bad == 0);
        /* refusals */
        /* a hung application still obeys the interrupt-level request */
        factory(old); app_hung = true; CHECK(update(new) == DFU_OK); app_hung = false; CHECK(runs(new, PAY_NEW));
        /* requested rollback swaps, and swaps back */
        uint32_t crc = 0u;
        confirm(); qh = qt = 0; ops = 0;
        CHECK(dfu_sender_rollback(&sio, 0x690u, &crc) == DFU_OK); CHECK(runs(old, PAY_OLD));
        CHECK(last_event()->event == DFU_EVENT_USER_ROLLBACK); CHECK(((const dfu_header_t *)(const void *)old)->payload_crc == crc);
        const long swap = ops;
        confirm(); qh = qt = 0; CHECK(dfu_sender_rollback(&sio, 0x690u, &crc) == DFU_OK); CHECK(runs(new, PAY_NEW));
        /* power loss at every step of a requested rollback: always one good image, never neither */
        static uint32_t snap[FLASH_SIZE / 4u];
        confirm(); memcpy(snap, flash, FLASH_SIZE);
        for(long n = 0; n < swap; n++)
        {
            memcpy(flash, snap, FLASH_SIZE); fail_at = -1; power_up(); start_app();
            qh = qt = 0; ops = 0; fail_at = n; (void)dfu_sender_rollback(&sio, 0x690u, &crc);
            if(powered) continue;
            reboot(); if(!runs(old, PAY_OLD) && !runs(new, PAY_NEW)) bad++;
        }
        CHECK(bad == 0);
        /* no backup: refused, application untouched */
        factory(old); qh = qt = 0; CHECK(dfu_sender_rollback(&sio, 0x690u, &crc) == DFU_ERR_NO_BACKUP); CHECK(runs(old, PAY_OLD));
        /* the log wraps when its 32 KB are full and keeps the newest entry */
        for(int i = 0; i < 1100; i++) { CHECK(update((i & 1) ? old : new) == DFU_OK); confirm(); }
        CHECK(last_event()->event == DFU_EVENT_INSTALLED && last_event()->sequence >= 1100u);
        factory(old); app_has_boot = false; CHECK(update(new) == DFU_ERR_REFUSED);
        factory(old); powered = false; CHECK(update(new) == DFU_ERR_NO_AMS);
        new = make(1, PAY_NEW, DFU_BOARD_ECU); factory(old);
        CHECK(update(new) == DFU_ERR_BOARD); reboot(); CHECK(runs(old, PAY_OLD));
        new = make(1, PAY_NEW, DFU_BOARD_AMS); new[3000] ^= 1u; factory(old);
        CHECK(update(new) == DFU_ERR_IMAGE_CRC); reboot(); CHECK(runs(old, PAY_OLD));
        /* blank chip stays in the bootloader and can still be loaded */
        new = make(1, PAY_NEW, DFU_BOARD_AMS);
        factory(old); memset(flash + 0x8000u, 0xFF, FLASH_SIZE - 0x8000u); power_up(); start_app();
        CHECK(!app_running); CHECK(update(new) == DFU_OK); CHECK(runs(new, PAY_NEW));
        printf("%s bank: %ld power-loss points swept\n", mode ? "dual" : "single", total);
    }
    /* serial framing: noise, corruption and split frames */
    {
        dfu_link_rx_t rx = {0};
        unsigned good = 0, wrong /* recovered while resynchronising */ = 0, sent_ok = 0;
        for(int k = 0; k < 20000; k++)
        {
            uint8_t pay[232], out[239];
            const uint8_t n = (uint8_t)((k & 1) ? 232 : 8);
            for(int i = 0; i < n; i++) pay[i] = (uint8_t)rand();
            size_t z = dfu_link_pack(out, (uint8_t)(1 + (k & 1)), pay, n);
            const bool hurt = (rand() % 10) == 0;
            if(hurt) out[rand() % z] ^= (uint8_t)(1 + rand() % 255);
            for(int i = rand() % 4; i > 0; i--) (void)dfu_link_feed(&rx, (uint8_t)(rand() & 0x7F));
            bool got = false;
            for(size_t i = 0; i < z; i++)
                if(dfu_link_feed(&rx, out[i])) { got = true; if(rx.buffer[2] != n || memcmp(&rx.buffer[3], pay, n)) wrong++; else good++; }
            (void)got; if(!hurt) sent_ok++;
        }
        CHECK((good + wrong) >= (sent_ok * 97u) / 100u && (good + wrong) <= sent_ok);
        printf("serial: %u of %u intact frames received\n", good + wrong, sent_ok);
    }
    printf("CAN DFU: %u checks, %u failures\n", checks, fails);
    return fails != 0;
}
