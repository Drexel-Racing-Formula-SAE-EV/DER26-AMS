#!/usr/bin/env bash
# Author: Mahad Faisal* (2026)
# usage: cli_link_test.sh <DER26-ECU checkout>   (two shared objects: both boards have an app.h)
set -euo pipefail
H="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; A="$H/../.."; E="$1"; T="$(mktemp -d)"; trap 'rm -rf "$T"' EXIT
mkdir -p "$T/e/app/update" "$T/a/app/update" "$T/a/logic/faults" "$T/a/drivers/can" "$T/a/shared/boot" "$T/a/shared/diag"
common='#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
extern uint32_t now_ms; void world(void); void pump(void);'
cat > "$T/e/app/app.h" <<C
$common
#define CLI_LINESZ 256
typedef struct { volatile bool msg_pending; } cli_t;
typedef struct { uint32_t id; uint8_t data[8]; } canbus_packet_t;
typedef struct { volatile uint32_t link_pending; volatile bool link_sent; } canbus_t;
typedef struct { int x; } app_data_t;
int canbus_transmit_ready(canbus_t *, const canbus_packet_t *);
int cli_printline(cli_t *, char *);
#define HAL_GetTick() now_ms
#define osDelay(n) do { for(unsigned i_ = 0; i_ < (n); i_++) world(); } while(0)
#define __DMB() __sync_synchronize()
#define taskENTER_CRITICAL()
#define taskEXIT_CRITICAL()
C
cat > "$T/e/side.c" <<'C'
#include "app/update/ecu_ams_link.c"
#include "shared/boot/dfu_shared.c"
#include <stdlib.h>
extern unsigned loss; void ams_rx(uint32_t, const uint8_t *); void ecu_printed(const char *);
static canbus_t bus; static cli_t term; static canbus_packet_t hold;
int canbus_transmit_ready(canbus_t *b, const canbus_packet_t *p)
{ if(b->link_pending) return 1; hold = *p; b->link_pending = 1; return 0; }
void bus_isr(void) /* a mailbox resolves later, in an interrupt */
{
    if(!bus.link_pending || rand() % 4) return;
    const bool ok = (unsigned)(rand() % 100) >= loss;
    bus.link_pending = 0; bus.link_sent = ok; if(ok) ams_rx(hold.id, hold.data);
}
int cli_printline(cli_t *c, char *s) { (void)c; ecu_printed(s); return 0; }
bool ecu_rx(uint32_t id, const uint8_t d[8]) { return ecu_ams_link_rx_isr(id, 8, d, now_ms); }
void ecu_tx_poll(void) { ecu_ams_link_tx_poll(&bus); }
int ecu_cli(const char *l) { return ecu_ams_cli(&term, l); }
void ecu_fw(void) { ecu_ams_fw_print(&term); }
C
cat > "$T/a/app/app.h" <<C
$common
#include "drivers/can/can_tx_scheduler.h"
#define CLI_LINESZ 128
#define HAL_OK 0
#define HAL_TIMEOUT 3
#define CLI_RESULT_REFUSED -10
#define AMS_ENABLE_CLI 1
#define AMS_ENABLE_SERVICE_CLI 1
#define AMS_ENABLE_IWDG 1
typedef struct { volatile bool stop_requested, report_cancel; } cli_device_t;
typedef struct { ams_can_tx_scheduler_t tx_scheduler; uint32_t tx_complete_count; } canbus_device_t;
typedef struct { struct { cli_device_t cli; canbus_device_t canbus; } board; void *cli_task; bool current_valid, task_heartbeat_fault; float current; struct { uint32_t boot_tick, safety_stale_mask; } heartbeat; } app_data_t;
bool canbus_tx_aux(canbus_device_t *, uint32_t, const uint8_t *);
int cli_printline(cli_device_t *, char *);
static inline bool cli_stop_line(const char *s) { (void)s; return false; }
#define osKernelGetTickCount() now_ms
#define ams_safety_tick_now() now_ms
#define osDelay(n) task_delay(n)
void task_delay(uint32_t n);
C
echo "#define task_wake_isr(task) ((void)(task))" > "$T/a/shared/diag/task_wait.h"
for f in main.h logic/faults/ams_safety.h app/cli.h; do : > "$T/a/$f"; done
cp "$A/drivers/can/can_tx_scheduler.h" "$T/a/drivers/can/"; cp "$A/app/update/can_dfu_app.h" "$T/a/app/update/"
# flash addresses become a RAM array; the two register-level functions are dropped
sed -E 's/^#define DFU_LOG_BASE .*/extern uint8_t fake_flash[];\n#define DFU_LOG_BASE (fake_flash + 0x8000u)/; s/^#define DFU_APP_SLOT .*/#define DFU_APP_SLOT (fake_flash + 0x20000u)/; s/^#define DFU_BACKUP_SLOT .*/#define DFU_BACKUP_SLOT (fake_flash + 0x80000u)/' "$A/shared/boot/dfu_shared.h" > "$T/a/shared/boot/dfu_shared.h"
sed -e '/^static void enter_bootloader/,/^}/c\static void enter_bootloader(void) { }' -e '/^static void confirm_image/,/^}/c\static void confirm_image(void) { }' "$A/app/update/can_dfu_app.c" > "$T/a/can_dfu_app.c"
cat > "$T/a/side.c" <<'C'
#include "can_dfu_app.c"
#include <ucontext.h>
_Alignas(8) uint8_t fake_flash[0x100000]; app_data_t app; static unsigned ams_executed; static char ams_last[256]; unsigned executed(void) { return ams_executed; } const char *last_line(void) { return ams_last; }
static ucontext_t main_ctx, task_ctx; static char stack[262144]; static uint32_t wake; static bool started;
void task_delay(uint32_t n) { wake = now_ms + n; do swapcontext(&task_ctx, &main_ctx); while((int32_t)(wake - now_ms) > 0); }
bool canbus_tx_aux(canbus_device_t *c, uint32_t id, const uint8_t *d) { return ams_can_tx_push_aux(&c->tx_scheduler, id, d); }
int cli_printline(cli_device_t *c, char *s) { return can_link_print(c, s, (uint32_t)strlen(s)); }
void ams_rx(uint32_t id, const uint8_t d[8]) { if(id == CAN_DFU_CLI_ID) can_link_on_frame_isr(d); }
static void cli_task(void)
{
    char line[CLI_LINESZ], text[160];
    for(;; task_delay(20u))
    {
        if(!can_link_take_line(line)) continue;
        ams_executed++; strcpy(ams_last, line);
        snprintf(text, sizeof(text), "echo %s", line); cli_printline(&app.board.cli, text);
        for(int i = 0; i < 120; i++) { snprintf(text, sizeof(text), "row %d of a long report, with some text behind it to fill the line", i); cli_printline(&app.board.cli, text); }
        cli_printline(&app.board.cli, "CMD done rc:0");
    }
}
bool ams_tx(uint32_t *id, uint8_t d[8])
{
    ams_can_tx_scheduler_t *s = &app.board.canbus.tx_scheduler; ams_can_tx_token_t t, u; ams_can_tx_frame_t f, g;
    if(!started) return false;
    if(!ams_can_tx_reserve_next(s, &t, &f)) return false;
    ams_can_tx_mark_loaded(s, &t);
    if(ams_can_tx_reserve_next(s, &u, &g)) __builtin_trap(); /* never two in flight */
    ams_can_tx_mark_complete(s, &t, true, now_ms);
    *id = f.id; memcpy(d, f.data, 8); return true;
}
void ams_publish(void)
{
    if(!started)
    {
        started = true; memset(fake_flash, 0xFF, sizeof(fake_flash)); ams_can_tx_scheduler_init(&app.board.canbus.tx_scheduler);
        getcontext(&task_ctx); task_ctx.uc_stack.ss_sp = stack; task_ctx.uc_stack.ss_size = sizeof(stack); makecontext(&task_ctx, cli_task, 0);
    }
    if(now_ms % 100u == 0u) can_link_publish(&app);
    swapcontext(&main_ctx, &task_ctx);
}
C
L="-O1 -g -fPIC -shared -Wl,-Bsymbolic"
gcc $L -Wall -Wextra -I"$T/e" -I"$E" "$T/e/side.c" -o "$T/libecu.so"
gcc $L -w -DAMS_CAN_BOOT=1 -I"$T/a" -I"$A" "$T/a/side.c" "$A/drivers/can/can_tx_scheduler.c" "$A/shared/boot/dfu_shared.c" -o "$T/libams.so"
gcc -O1 -g -Wall -rdynamic "$H/cli_link_test.c" "$T/libecu.so" "$T/libams.so" -Wl,-rpath,"$T" -o "$T/run"
timeout 120 "$T/run"
