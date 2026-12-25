/* Runs the real AMS (app.c, every task and driver) on a simulated microsecond
 * clock against four simulated ADBMS6830 chips on a daisy chain, thermistor
 * muxes, the DHAB current sensor, a CAN controller and a 60-cell pack.
 *   ams_rig            number of scenarios
 *   ams_rig N [t]      scenario N (t = trace)
 *   ams_rig xSEED [t]  1-5 random faults
 *   ams_rig N - P S    scenario N with a fraction P of cell replies garbled, seed S
 * RIG_END = run length in ms
 * RIG_SOC = start the pack at this state of charge, rest it 12 s, then
 * discharge it along the P42A tables (default: fixed voltage)
 * with RIG_SOC: RIG_AMB = air temperature, the cells then warm up with the
 * current; RIG_R = resistance against the table; RIG_PULL="A,s,A,s" = current
 * and seconds of the pull and of the pause, never above the limit
 * RIG_TRUTH=file: its true state of charge */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <ucontext.h>
#include "app/app.h"
#include "drivers/cell_monitor/adbms6830_functions.h"
#include "logic/cells/thermistor_model.h"
#include "drivers/cell_monitor/ams_spi6_transport.h"
#include "logic/current/current_fault.h"
#include "logic/cells/voltage_fault.h"
#include "logic/estimator/ams_estimator_lut.h"
#include "logic/faults/ams_safety.h"
#include "app/update/can_dfu_app.h"
#include "drivers/chip_supply.h"
#define N 4
#define ADG728_U2_ADDR 0x4Cu
#define ADG728_U3_ADDR 0x4Du
#define ADG728_U4_ADDR 0x4Eu
extern app_data_t app;
extern uint16_t Pec15_Calc(uint8_t len, uint8_t *data);
static double rnd01(void) { return rand() / (double)RAND_MAX; }
static bool chance(double p) { return p > 0 && rnd01() < p; }

ADC_HandleTypeDef hadc1, hadc2; CAN_HandleTypeDef hcan1; SPI_HandleTypeDef hspi6; TIM_HandleTypeDef htim1, htim2, htim3, htim4, htim5; UART_HandleTypeDef huart3;
uint32_t SystemCoreClock = 216000000u, _estack, _ams_ram_start;
static uint64_t now; static bool trace, running; static uint32_t base_tick;
#define MS ((uint32_t)(now / 1000u))

/* ---------------------------------------------------------------- faults */
static struct { double pec, cmdloss, late, busload, spi_err; bool chain_dead, adc_dead, can_dead, can_short, can_noack, mux_nack, spi_timeout; int cut_at, adc50, adc800; int open_cell, spike_cell, therm_open, therm_open_extra, mux_stuck; double cell_dv[60], temp_dc[96], amps; int imd_hz; bool reset_chip[N]; uint32_t late_us; bool keep_ctr; int deaf; } Flt;   /* keep_ctr: a reset that the counter does not show; deaf: chip that takes no settings */
static struct { bool on; double pec, amps, mv; bool can_short; } Nz;   /* RIG_NOISE=1 or scenario 65: inverter noise, only while current flows */
static double noise_a, limit_sum; static uint32_t limit_n;     /* RIG_NOISE_A = only +/- this much on the current sensor */
static double pack_ocv = 3900, amps, cell_mv_now[60], temp_now[96]; static bool air;

/* ------------------------------------------------------------------ RTOS */
typedef struct { ucontext_t c; void (*fn)(void *); void *arg; uint64_t wake; unsigned prio; uint32_t notes; bool waits_note, live; void *mutex; const char *name; char *stack; } task_t;
static task_t tk[12]; static int ntk, cur = -1; static ucontext_t sched; static int crit;
typedef struct { int owner, depth; } mtx_t; static mtx_t mtx[4]; static int nmtx;
static void hw_run(void); static uint64_t hw_next(void); static void can_sync(void);
static void tramp(int i) { tk[i].fn(tk[i].arg); tk[i].live = false; }
TaskHandle_t xTaskCreateStatic(TaskFunction_t fn, const char *const n, const uint32_t d, void *const a, UBaseType_t p, StackType_t *const s, StaticTask_t *const t)
{ (void)d; (void)s; (void)t; task_t *k = &tk[ntk]; k->fn = fn; k->arg = a; k->prio = p; k->name = n; k->live = true; k->stack = malloc(512 * 1024); getcontext(&k->c);
  k->c.uc_stack.ss_sp = k->stack; k->c.uc_stack.ss_size = 512 * 1024; k->c.uc_link = &sched; makecontext(&k->c, (void (*)(void))tramp, 1, ntk); return (TaskHandle_t)&tk[ntk++]; }
static bool ready(int i) { task_t *k = &tk[i]; if(!k->live) return false; if(k->mutex) { mtx_t *m = k->mutex; if(m->owner < 0) return true; } if(k->waits_note && k->notes) return true; return k->wake <= now; }
static int best(void) { int b = -1; for(int i = 0; i < ntk; i++) if(ready(i) && (b < 0 || tk[i].prio > tk[b].prio)) b = i; return b; }
static void tick_regs(void) { DWT->CYCCNT = (uint32_t)(now * 216u); }
static void block(uint64_t wake) { tk[cur].wake = wake; swapcontext(&tk[cur].c, &sched); }
static void preempt(void) { if(cur < 0 || crit) return; for(int i = 0; i < ntk; i++) if(i != cur && tk[i].prio > tk[cur].prio && ready(i)) { block(now); return; } }
static void spend(uint64_t end) { while(now < end) { uint64_t t = end; const uint64_t h = hw_next(); if(h > now && h < t) t = h; for(int i = 0; i < ntk; i++) if(i != cur && tk[i].live && tk[i].wake > now && tk[i].wake < t) t = tk[i].wake; now = t; tick_regs(); hw_run(); preempt(); } }
static void run_until(uint64_t end)
{ while(now < end) { hw_run(); const int b = best(); if(b >= 0) { cur = b; tk[b].wake = UINT64_MAX; swapcontext(&sched, &tk[b].c); cur = -1; continue; }
    uint64_t t = hw_next(); for(int i = 0; i < ntk; i++) if(tk[i].live && tk[i].wake < t) t = tk[i].wake; now = t > now ? t : now + 1; tick_regs(); } }
uint32_t osKernelGetTickCount(void) { return MS + base_tick; }
TickType_t xTaskGetTickCount(void) { return MS + base_tick; } TickType_t xTaskGetTickCountFromISR(void) { return MS + base_tick; }
uint32_t HAL_GetTick(void) { return MS + base_tick; }
BaseType_t xTaskGetSchedulerState(void) { return running ? taskSCHEDULER_RUNNING : taskSCHEDULER_NOT_STARTED; }
TaskHandle_t xTaskGetCurrentTaskHandle(void) { return cur < 0 ? NULL : (TaskHandle_t)&tk[cur]; }
osStatus_t osDelay(uint32_t t) { uint64_t w = ((uint64_t)MS + t) * 1000u; if(chance(Flt.late)) w += (uint64_t)(rnd01() * Flt.late_us); if(cur < 0) { spend(w); return osOK; } block(w); return osOK; }
void vTaskDelete(TaskHandle_t h) { (void)h; tk[cur].live = false; swapcontext(&tk[cur].c, &sched); }
void rig_yield(void) { preempt(); }
osMutexId_t osMutexNew(const osMutexAttr_t *a) { (void)a; mtx[nmtx].owner = -1; return (osMutexId_t)&mtx[nmtx++]; }
osStatus_t osMutexAcquire(osMutexId_t id, uint32_t t)
{ mtx_t *m = (mtx_t *)id; if(m->owner >= 0 && m->owner == cur) { m->depth++; return osOK; } if(cur < 0) { return osOK; }
  const uint64_t end = t == osWaitForever ? UINT64_MAX : (uint64_t)(MS + (uint64_t)t) * 1000u;
  while(m->owner >= 0) { if(now >= end) return t ? osErrorTimeout : osErrorResource; tk[cur].mutex = m; block(end); tk[cur].mutex = NULL; } m->owner = cur; m->depth = 1; return osOK; }
osThreadId_t osMutexGetOwner(osMutexId_t id) { const int o = ((mtx_t *)id)->owner; return (o < 0) ? NULL : (osThreadId_t)&tk[o]; }
/* app/update is not in the rig. */
void timeline_flash_start(void) {}
void timeline_flash_poll(bool bms_ok) { (void)bms_ok; }
osStatus_t osMutexRelease(osMutexId_t id) { mtx_t *m = (mtx_t *)id; if(cur < 0) return osOK; if(m->owner != cur) return osErrorResource; if(--m->depth == 0) { m->owner = -1; preempt(); } return osOK; }
BaseType_t xTaskGenericNotify(TaskHandle_t h, UBaseType_t i, uint32_t v, eNotifyAction a, uint32_t *p) { (void)i; (void)v; (void)a; (void)p; ((task_t *)h)->notes++; preempt(); return pdPASS; }
/* As FreeRTOS 11.3.1. */
TickType_t xTaskPeriodicDelay(TickType_t *const last, const TickType_t period)
{
    const TickType_t now = xTaskGetTickCount(), gone = now - *last, periods = gone / period;
    *last += periods * period;
    (void)osDelay(period - (gone - (periods * period)));
    return periods;
}
uint32_t ulTaskGenericNotifyTake(UBaseType_t i, BaseType_t clr, TickType_t t) { (void)i; (void)clr; task_t *k = &tk[cur]; if(!k->notes) { k->waits_note = true; block(((uint64_t)MS + t) * 1000u); k->waits_note = false; } const uint32_t n = k->notes; k->notes = 0; return n; }
void vPortEnterCritical(void) { crit++; can_sync(); } void vPortExitCritical(void) { can_sync(); if(crit) crit--; }
size_t xPortGetFreeHeapSize(void) { return 30000; } size_t xPortGetMinimumEverFreeHeapSize(void) { return 30000; }
void *pvPortMalloc(size_t n) { return malloc(n); } void vPortFree(void *p) { free(p); }
uint32_t crash_image_crc(void) { return 0; }
static bool stack_low; UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t h) { return stack_low && (h == app.cli_task || h == app.fan_task) ? 20 : 2000; }
static uint64_t us_base;
uint32_t rig_us(TIM_HandleTypeDef *h) { (void)h; now++; tick_regs(); preempt(); return (uint32_t)(now - us_base) & 0xFFFFu; }
void rig_us_set(TIM_HandleTypeDef *h, uint32_t v) { (void)h; us_base = now - v; }
static void finish(const char *why);
void rig_reset(void) { finish("RESET (panic)"); exit(1); }

/* ------------------------------------------------------------ cell chips */
typedef struct { uint8_t cfga[6], cfgb[6], pwm[2][6], comm[6], mux[3]; uint8_t ctr; bool muted, snapped, conv; uint64_t conv_at, aux_at; uint8_t aux_ch; int16_t cell[16], snap_cell[16], aux[4]; uint8_t c4, c5; uint8_t ovuv[4]; } chip_t;
static chip_t ch[N]; static bool wire_tests; static uint8_t cell_pull[N], aux_pull[N];     /* cell_monitor/record.c: the currents of the open wire tests */
static uint64_t link_at; static unsigned wake_pulses; static GPIO_PinState cs_now = GPIO_PIN_SET; static unsigned lost_cmds, bad_pec;
static int16_t mvcode(double mv) { double c = (mv / 1000.0 - 1.5) / 150e-6; return (int16_t)lrint(c < -10000 ? -10000 : c > 32700 ? 32700 : c); }
static void chip_reset(int i) { chip_t *c = &ch[i]; memset(c, 0, sizeof *c); c->cfga[0] = 1; c->cfga[3] = 0xFF; c->cfga[4] = 3; c->c4 = 0xFF; c->c5 = 0x9F; memset(c->ovuv, 0xFF, 4); for(int k = 0; k < 16; k++) c->cell[k] = c->snap_cell[k] = INT16_MIN; for(int k = 0; k < 4; k++) c->aux[k] = INT16_MIN; }
static void inc(chip_t *c) { c->ctr = (uint8_t)(c->ctr % 63u + 1u); }
static void chip_convert(int i)     /* continuous C conversion: always the latest cell voltages */
{ chip_t *c = &ch[i]; if(!c->conv || now < c->conv_at + 1000u) return;
  for(int k = 0; k < 15; k++) { double v = cell_mv_now[i * 15 + k]; const int g = i * 15 + k; if(Flt.open_cell == g + 1) v = 200; if(Flt.open_cell == g + 2) v *= 1.5; if(Flt.spike_cell == g + 1) v = 4450; if(wire_tests && cell_pull[i] == 1 + !(k & 1)) v *= .9; c->cell[k] = mvcode(v + (rnd01() - .5) * (.6 + 2 * Nz.mv)); }
  c->cell[15] = mvcode(0); const int vuv = (int16_t)((c->cfgb[0] | (c->cfgb[1] & 15) << 8) << 4) >> 4, vov = (int16_t)((c->cfgb[1] >> 4 | c->cfgb[2] << 4) << 4) >> 4;
  for(int k = 0; k < 15; k++) { if(c->cell[k] < vuv * 16) c->ovuv[k / 4] |= (uint8_t)(1u << (k % 4 * 2)); if(c->cell[k] > vov * 16) c->ovuv[k / 4] |= (uint8_t)(2u << (k % 4 * 2)); } }
static void chip_flags(chip_t *c) { const uint8_t f = c->cfga[1]; if(f & 3) c->c5 |= 1; if((f & 0x0C) == 4) c->c4 |= 0x40; if((f & 0x0C) == 0x0C) c->c4 |= 0x80; if(f & 0x10) c->c5 |= 4; if(f & 0x20) c->c4 |= 0x0A; if(f & 0x40) c->c4 |= 5; if(f & 0x80) c->c5 |= 2; }
static void chip_aux(int i)
{ chip_t *c = &ch[i]; if(!c->aux_at || now < c->aux_at) return; c->aux_at = 0;
  for(int m = 0; m < 3; m++) if(c->aux_ch == 0x10 || c->aux_ch == 0x11 + m) { int s = -1; for(int b = 0; b < 8; b++) if(c->mux[m] == (1u << b)) s = m * 8 + b; if(s >= 0 && Flt.mux_stuck == i * 3 + m + 1) s = m * 8 + 3; int16_t code = mvcode(5000);
      if(s >= 0) { const int g = i * 24 + s; if(Flt.therm_open && g + 1 >= Flt.therm_open && g + 1 <= Flt.therm_open + Flt.therm_open_extra) code = mvcode(5); else { (void)thermistor_adbms_raw_from_temperature_c((float)temp_now[g], 5.0f, &code); code = (int16_t)(code + g * 53 % 161 - 80); /* 1 % part tolerance */ } } if(wire_tests && aux_pull[i]) code = (int16_t)(code + (aux_pull[i] == 1 ? -700 : 700)); c->aux[m] = code; } }
static bool chain_ok(int i) { return !Flt.chain_dead && !(Flt.cut_at && i >= Flt.cut_at - 1); }
static void put16(uint8_t *p, int v) { p[0] = (uint8_t)v; p[1] = (uint8_t)((unsigned)v >> 8); }
static void chip_read(int i, uint16_t cmd, uint8_t *p)
{ chip_t *c = &ch[i]; chip_convert(i); chip_aux(i); memset(p, 0xFF, 6); const int16_t *cv = c->snapped ? c->snap_cell : c->cell;
  static const uint8_t cg[6][5] = {{0x04,0x44,0x03,0x12},{0x06,0x46,0x05,0x13},{0x08,0x48,0x07,0x14},{0x0A,0x4A,0x0D,0x15},{0x09,0x49,0x0E,0x16},{0x0B,0x4B,0x0F,0x17}};
  if(cmd >> 8 == 0) for(int g = 0; g < 6; g++) for(int f = 0; f < 4; f++) if(cg[g][f] == (cmd & 0xFF)) { for(int k = 0; k < 3; k++) put16(p + 2 * k, g * 3 + k < 16 ? cv[g * 3 + k] : -1); return; }
  switch(cmd) {
    case 0x0002: memcpy(p, c->cfga, 6); p[5] = (uint8_t)((p[5] & ~0x30) | (c->snapped ? 0x20 : 0) | (c->muted ? 0x10 : 0)); break;
    case 0x0026: memcpy(p, c->cfgb, 6); break;
    case 0x0022: memcpy(p, c->pwm[0], 6); break; case 0x0023: memcpy(p, c->pwm[1], 6); p[2] = p[3] = p[4] = p[5] = 0xFF; break;
    case 0x0019: case 0x001C: for(int k = 0; k < 3; k++) put16(p + 2 * k, c->aux[k]); break;
    case 0x001A: case 0x001B: case 0x001F: case 0x001D: case 0x001E: case 0x0025: for(int k = 0; k < 3; k++) put16(p + 2 * k, mvcode(3000)); break;
    case 0x0030: put16(p, 10000); put16(p + 2, 5150); put16(p + 4, 10000); break;
    case 0x0031: put16(p, mvcode(3200)); put16(p + 2, mvcode(5000)); put16(p + 4, 10000); break;
    case 0x0072: c->c5 |= 0x10; /* fall through */
    case 0x0032: { const uint32_t t = c->conv && now > c->conv_at ? (uint32_t)((now - c->conv_at) / 250u) & 0x1FFFu : 0; p[0] = p[1] = 0; p[2] = (uint8_t)(t >> 8 & 0x1F); p[3] = (uint8_t)t; p[4] = c->c4; p[5] = c->c5; } break;
    case 0x0033: memcpy(p, c->ovuv, 4); p[4] = 0; p[5] = 62; break;
    case 0x0034: memset(p, 0, 6); p[4] = 0xFF; p[5] = 0x13; break;
    case 0x002C: p[0] = (uint8_t)i; p[1] = ADBMS6830B_DEVICE_ID << 1; p[2] = 1; p[3] = 2; p[4] = 3; p[5] = 4; break;
    case 0x0722: memcpy(p, c->comm, 6); break;
    default: if(trace) printf("%u unknown read %04x\n", MS, cmd); } }
static void chip_cmd(int i, uint16_t cmd, const uint8_t *w)     /* w = this chip's 6 data bytes or NULL */
{ if(w && Flt.deaf == i + 1) { inc(&ch[i]); return; } chip_t *c = &ch[i]; const uint8_t hi = (uint8_t)(cmd >> 8), lo = (uint8_t)cmd; chip_convert(i); chip_aux(i);
  if(cmd == 0x0027) { chip_reset(i); return; } if(cmd == 0x002E) { c->ctr = 0; return; }
  if(cmd == 0x0723) { int m = (w ? 0 : 0); (void)m; const uint8_t a = c->comm[1] >> 1; bool ack = false; static const uint8_t ma[3] = {ADG728_U2_ADDR, ADG728_U3_ADDR, ADG728_U4_ADDR}; for(int k = 0; k < 3; k++) if(ma[k] == a && !Flt.mux_nack) { c->mux[k] = c->comm[3]; ack = true; }
      c->comm[0] = (uint8_t)(0x60 | (ack ? 7 : 0xF)); c->comm[2] = (uint8_t)(0x70 | (ack ? 7 : 0xF)); c->comm[4] = 0x1F; c->comm[5] = 0xFF; inc(c); return; }
  if(w) { switch(cmd) { case 0x0001: memcpy(c->cfga, w, 6); break; case 0x0024: memcpy(c->cfgb, w, 6); break; case 0x0020: memcpy(c->pwm[0], w, 6); break; case 0x0021: memcpy(c->pwm[1], w, 6); break; case 0x0721: memcpy(c->comm, w, 6); break;
      case 0x0717: c->c4 &= (uint8_t)~w[4]; c->c5 &= (uint8_t)~w[5]; break; case 0x0715: for(int k = 0; k < 4; k++) c->ovuv[k] &= (uint8_t)~w[k]; break; default: if(trace) printf("%u unknown write %04x\n", MS, cmd); } inc(c); return; }
  if(cmd == 0x002D) { c->snapped = true; memcpy(c->snap_cell, c->cell, sizeof c->cell); inc(c); return; } if(cmd == 0x002F) { c->snapped = false; inc(c); return; }
  if(cmd == 0x0028) { c->muted = true; inc(c); return; } if(cmd == 0x0029) { c->muted = false; inc(c); return; }
  if((hi & 0xFE) == 2 && (lo & 0x60) == 0x60) { cell_pull[i] = lo & 3; c->conv = true; c->conv_at = now; chip_flags(c); inc(c); return; }         /* ADCV */
  if((hi & 0xFE) == 4) { aux_pull[i] = (hi & 1) ? ((lo & 0x80) ? 2 : 1) : 0; c->aux_ch = (lo & 0x10) ? (uint8_t)(lo & 0x1F) : (uint8_t)(0x10 | (lo & 0xF) | ((lo & 0xF) ? 0 : 0)); if(!(lo & 0x10)) c->aux_ch = (uint8_t)(0x11 + (lo & 3) - 1); c->aux_at = now + (c->aux_ch == 0x10 ? 15000u : 1112u); inc(c); return; }
  if(hi >= 1 && hi <= 6) { inc(c); return; } if(hi == 7) { if(lo == 0x11) for(int k = 0; k < 16; k++) c->cell[k] = INT16_MIN; inc(c); return; }
  if(trace) printf("%u unknown command %04x\n", MS, cmd); }

/* For cell_monitor/record.c: every frame and every edge of a chip select. */
static void (*on_wire_frame)(const uint8_t *tx, bool reads, uint16_t n, uint32_t div, uint64_t start); static void (*on_wire_select)(char chain, bool low);
static bool (*frame_fails)(void);     /* cut this frame off in the middle */
static HAL_StatusTypeDef spi(SPI_HandleTypeDef *h, const uint8_t *tx, uint8_t *rx, uint16_t n)
{
  const uint32_t div = 1u << (((h->Init.BaudRatePrescaler & SPI_CR1_BR) >> 3u) + 1u); const uint64_t end = now + ((uint64_t)n * 8u * div + 107u) / 108u;
  if(on_wire_frame) on_wire_frame(tx, rx != NULL, n, div, now);
  if(frame_fails && frame_fails()) { if(rx) memset(rx, 0xFF, n); return HAL_TIMEOUT; }
  const bool dma = running && n >= 16; if(dma && cur >= 0) block(end); else spend(end);
  if(Flt.spi_timeout || chance(Flt.spi_err)) return HAL_TIMEOUT;
  if(now - link_at > 6500u) wake_pulses = 0; if(wake_pulses < N) { lost_cmds++; if(rx) memset(rx, 0xFF, n); return HAL_OK; }
  link_at = now; wake_pulses = N; if(n < 4) { if(rx) memset(rx, 0xFF, n); return HAL_OK; }
  const uint16_t cmd = (uint16_t)(tx[0] << 8 | tx[1]); uint8_t t[2] = {tx[0], tx[1]}; const uint16_t pec = Pec15_Calc(2, t); const bool good = tx[2] == pec >> 8 && tx[3] == (pec & 255);
  if(rx) memset(rx, 0xFF, n); if(!good) { if(trace) printf("%u bad command PEC %04x\n", MS, cmd); return HAL_OK; }
  const bool poll = tx[0] == 7 && (tx[1] >= 0x18 && tx[1] <= 0x1F); bool gone = false;
  for(int i = 0; i < N; i++) { if(!chain_ok(i) || gone) { gone = true; continue; } if(chance(Flt.cmdloss)) continue;
    if(rx && !poll) { if(4 + 8 * i + 8 > n) continue; uint8_t *p = rx + 4 + 8 * i; chip_read(i, cmd, p); p[6] = (uint8_t)(ch[i].ctr << 2); const uint16_t q = pec10_calc(1, 6, p); p[6] |= (uint8_t)(q >> 8); p[7] = (uint8_t)q; if(chance(Flt.pec + Nz.pec)) { p[rand() % 8] ^= (uint8_t)(1u << (rand() % 8)); bad_pec++; } }
    else { const bool wr = n >= 4 + 8 * N && cmd != 0x0723; const uint8_t *w = wr ? tx + 4 + 8 * (N - 1 - i) : NULL; chip_cmd(i, cmd, w); } }
  if(poll && rx) { bool busy = false; for(int i = 0; i < N; i++) busy |= ch[i].aux_at > now; for(int k = 4; k < n; k++) rx[k] = busy ? 0 : 0xFF; }
  return HAL_OK;
}
bool ams_spi6_is_quarantined(const SPI_HandleTypeDef *h) { (void)h; return false; }
HAL_StatusTypeDef ams_spi6_transfer_observed(SPI_HandleTypeDef *h, uint8_t *tx, uint8_t *rx, uint16_t n, uint32_t to, bool *att) { (void)to; if(att) *att = true; return spi(h, tx, rx, n); }
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *h, uint8_t *p, uint16_t n, uint32_t t) { (void)t; return spi(h, p, NULL, n); }
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *h, uint8_t *tx, uint8_t *rx, uint16_t n, uint32_t t) { (void)t; return spi(h, tx, rx, n); }

/* ------------------------------------------------------------------ pins */
__attribute__((noinline)) void rig_drop(void) { __asm__ volatile(""); }
static bool bms; static uint64_t bms_rise, bms_fall; static unsigned bms_drops; static bool counting; static uint32_t first_drop;
void HAL_GPIO_WritePin(GPIO_TypeDef *p, uint16_t pin, GPIO_PinState s)
{ if(p == BMS_OK_GPIO_Port && pin == BMS_OK_Pin) { if((bool)s != bms) { bms = s; if(s) bms_rise = now; else { bms_fall = now; if(counting) { rig_drop(); if(!bms_drops) first_drop = MS; bms_drops++; } } if(trace) printf("%u BMS_OK %d blockers %x state %d\n", MS, s, app.bms_supervisor_blockers, app.state); } }
  if((p == CS_A_GPIO_Port && pin == CS_A_Pin) || (p == CS_B_GPIO_Port && pin == CS_B_Pin)) { if(on_wire_select) on_wire_select(p == CS_A_GPIO_Port && pin == CS_A_Pin ? 'A' : 'B', s == GPIO_PIN_RESET); if(cs_now != s && s == GPIO_PIN_SET) { if(now - link_at > 6500u) wake_pulses = 0; wake_pulses++; link_at = now; } cs_now = s; } }
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *p, uint16_t pin) { if((p == CS_A_GPIO_Port && pin == CS_A_Pin) || (p == CS_B_GPIO_Port && pin == CS_B_Pin)) return cs_now; if(p == BMS_OK_GPIO_Port && pin == BMS_OK_Pin) return bms ? GPIO_PIN_SET : GPIO_PIN_RESET; return GPIO_PIN_SET; }
void HAL_GPIO_Init(GPIO_TypeDef *p, GPIO_InitTypeDef *i) { (void)p; (void)i; }
HAL_StatusTypeDef HAL_ADC_ConfigChannel(ADC_HandleTypeDef *h, ADC_ChannelConfTypeDef *c) { (void)h; (void)c; return HAL_OK; }
uint8_t call_stack_read(TaskHandle_t t, uint32_t sp, uint32_t *a, uint8_t n) { (void)t; (void)sp; (void)a; (void)n; return 0; }
void HAL_NVIC_SetPriority(IRQn_Type n, uint32_t p, uint32_t s) { (void)n; (void)p; (void)s; } void HAL_NVIC_EnableIRQ(IRQn_Type n) { (void)n; }
static uint64_t adc_done[2];     /* 492 clocks at 18 MHz, 3 us to switch on */
HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *h) { adc_done[h == &hadc2] = now + 31u; return Flt.adc_dead ? HAL_ERROR : HAL_OK; } HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef *h, uint32_t t) { (void)t; if(running && adc_done[h == &hadc2] > now) spend(adc_done[h == &hadc2]); return HAL_OK; }
static double zero_a; /* current sensor zero error */ static double pickup, ripple; /* noise at the converter, in A of the 800 A channel; amplitude of a real 215 Hz current */
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *h) { const bool lo = h == &hadc2; if(lo && Flt.adc50) return (uint32_t)Flt.adc50 - 1u; if(!lo && Flt.adc800) return (uint32_t)Flt.adc800 - 1u;
  const double i = -amps - zero_a + (rnd01() - .5) * 2 * Nz.amps;  /* the DHAB is mounted reversed; the driver flips it */ double v = 2.5 + i * (lo ? .04 : .0025); v = v < .28 ? .28 : v > 4.72 ? 4.72 : v; if(pickup > 0) v += (rnd01() - .5) * 2 * pickup * .0025; return (uint32_t)lrint(v * .6 / 3.3 * 4095 + (rnd01() - .5) * 2); }
static uint32_t channel_bad;    /* last ms with a stuck current channel */
#if AMS_CURRENT_STREAM
/* The sample stream: 100 pairs a millisecond where the DMA registers say, until the converter dies. */
static uint32_t stop_at; static unsigned ring_n;   /* RIG_STOP = when noise stops the DMA, changes a setting and stops the timer */
static void ring_ms(void) { if(Flt.adc50 || Flt.adc800) channel_bad = MS; if(stop_at) { if(MS == stop_at) DMA2_Stream0->CR &= ~DMA_SxCR_EN; if(MS == stop_at + 1000u) ADC1->SMPR2 ^= 7u << 9; if(MS == stop_at + 2000u) TIM8->CR1 = 0; if(MS == stop_at + 3000u) DMA2_Stream0->NDTR = (DMA2_Stream0->NDTR + 2000u) % 4096u + 1u; } if(!(DMA2_Stream0->CR & DMA_SxCR_EN) || !(TIM8->CR1 & TIM_CR1_CEN) || Flt.adc_dead) return; uint32_t *const to = (uint32_t *)(uintptr_t)DMA2_Stream0->M0AR; const double keep = amps; for(int i = 0; i < 100; i++) { amps = keep + (MS > 7000u ? ripple : 0) * sin(6.283185307 * 215e-5 * ring_n++); const uint32_t hi = HAL_ADC_GetValue(&hadc1), lo = HAL_ADC_GetValue(&hadc2); to[4096u - DMA2_Stream0->NDTR] = (lo << 16) | hi; if(--DMA2_Stream0->NDTR == 0u) DMA2_Stream0->NDTR = 4096u; } amps = keep; }
void chip_supply_watch(void) {}
#else
#define ring_ms() ((void)0)
#endif
static unsigned supply_n; void chip_supply_init(void) {} void chip_supply_sample(void) { supply_n++; } chip_supply_t chip_supply_get(void) { return (chip_supply_t){ .valid = supply_n > 0, .supply_mv = 3290, .temp_deci_c = 412, .dips = 2 }; }
HAL_StatusTypeDef HAL_TIM_Base_Start(TIM_HandleTypeDef *h) { (void)h; return HAL_OK; } HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *h, uint32_t c) { (void)h; (void)c; return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_IC_Start_IT(TIM_HandleTypeDef *h, uint32_t c) { (void)h; (void)c; return HAL_OK; } HAL_StatusTypeDef HAL_TIM_IC_Start(TIM_HandleTypeDef *h, uint32_t c) { (void)h; (void)c; return HAL_OK; }
/* IMD PWM: no signal, or imd_hz with 50 % duty (50 Hz = ground fault). */
uint32_t HAL_TIM_ReadCapturedValue(const TIM_HandleTypeDef *h, uint32_t c) { (void)h; const uint32_t total = Flt.imd_hz ? app.board.imd.clock_freq / (uint32_t)Flt.imd_hz : 0u; return c == app.board.imd.total_channel ? total : total / 2u; }
uint32_t HAL_RCC_GetPCLK2Freq(void) { return 108000000u; } uint32_t HAL_RCC_GetPCLK1Freq(void) { return 54000000u; } void HAL_RCC_GetClockConfig(RCC_ClkInitTypeDef *c, uint32_t *l) { c->APB1CLKDivider = RCC_HCLK_DIV4; *l = 7; }
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *h, const uint8_t *p, uint16_t n) { (void)h; (void)p; (void)n; return HAL_OK; } HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *p, uint16_t n) { (void)h; (void)p; (void)n; return HAL_OK; }
uint32_t HAL_UART_GetError(const UART_HandleTypeDef *h) { (void)h; return 0; } HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *h) { (void)h; return HAL_OK; } HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *h) { (void)h; return HAL_OK; }
void can_dfu_app_poll(app_data_t *d) { (void)d; } void can_dfu_app_on_frame_isr(const uint8_t d[8]) { (void)d; } void can_dfu_serial_poll(app_data_t *d) { (void)d; }
void can_link_publish(app_data_t *d) { (void)d; } void can_link_on_frame_isr(const uint8_t d[8]) { (void)d; } int can_link_print(cli_device_t *c, const char *l, uint32_t n) { (void)c; (void)l; (void)n; return 0; }

/* ------------------------------------------------------------------- CAN */
extern void canbus_irq_handler(CAN_HandleTypeDef *);
static uint32_t tsr = CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2; static bool abrq[3]; static int on_wire = -1; static uint64_t wire_end, boff_since, dead_since; static bool boff, irq_pending; static uint64_t next_ms = 1000;
static void on_frame(uint32_t id, const uint8_t d[8]);
static void can_sync(void) { CAN_TypeDef *c = hcan1.Instance; if(!c) return; for(int i = 0; i < 3; i++) if(c->TSR & (CAN_TSR_ABRQ0 << (8 * i))) abrq[i] = true; for(int i = 0; i < 3; i++) if(c->sTxMailBox[i].TIR & CAN_TI0R_TXRQ) tsr &= ~(CAN_TSR_TME0 << i); c->TSR = tsr; if(boff) c->ESR |= CAN_ESR_BOFF; else c->ESR &= ~CAN_ESR_BOFF; }
static void can_done(int i, bool ok) { hcan1.Instance->sTxMailBox[i].TIR &= ~CAN_TI0R_TXRQ; abrq[i] = false; tsr |= (CAN_TSR_RQCP0 | (ok ? CAN_TSR_TXOK0 : 0)) << (8 * i) | CAN_TSR_TME0 << i; can_sync(); }
void HAL_CAN_IRQHandler(CAN_HandleTypeDef *h) { if(!(h->Instance->IER & CAN_IT_TX_MAILBOX_EMPTY)) return; const uint32_t s = tsr; void (*ok[])(CAN_HandleTypeDef *) = {HAL_CAN_TxMailbox0CompleteCallback, HAL_CAN_TxMailbox1CompleteCallback, HAL_CAN_TxMailbox2CompleteCallback}, (*ab[])(CAN_HandleTypeDef *) = {HAL_CAN_TxMailbox0AbortCallback, HAL_CAN_TxMailbox1AbortCallback, HAL_CAN_TxMailbox2AbortCallback};
  for(int i = 0; i < 3; i++) if(s & (CAN_TSR_RQCP0 << (8 * i))) { tsr &= ~((CAN_TSR_RQCP0 | CAN_TSR_TXOK0) << (8 * i)); can_sync(); (s & (CAN_TSR_TXOK0 << (8 * i)) ? ok : ab)[i](h); } }
static void can_step(void)
{ CAN_TypeDef *c = hcan1.Instance; if(hcan1.State != HAL_CAN_STATE_LISTENING) return; can_sync();
  const bool dead = Flt.can_dead || Flt.can_short || Nz.can_short; bool want = false; for(int i = 0; i < 3; i++) want |= (c->sTxMailBox[i].TIR & CAN_TI0R_TXRQ) != 0; if(!dead || boff || ((Flt.can_short || Nz.can_short) && !want)) dead_since = now;
  if(on_wire >= 0 && now >= wire_end) { const int i = on_wire; on_wire = -1; if(!dead && !Flt.can_noack && (c->sTxMailBox[i].TIR & CAN_TI0R_TXRQ)) { uint8_t d[8]; memcpy(d, (void *)&c->sTxMailBox[i].TDLR, 4); memcpy(d + 4, (void *)&c->sTxMailBox[i].TDHR, 4); on_frame(c->sTxMailBox[i].TIR >> CAN_TI0R_STID_Pos, d); can_done(i, true); } }
  if(dead && now - dead_since > (Flt.can_short || Nz.can_short ? 2000u : 5000u) && !boff) { boff = true; boff_since = now; c->MSR |= CAN_MSR_ERRI; can_sync(); if(c->IER & CAN_IT_ERROR) canbus_irq_handler(&hcan1); }
  if(boff && Flt.can_dead) boff_since = now; if(boff && now - boff_since > 1500u) { boff = false; dead_since = now; can_sync(); }
  for(int i = 0; i < 3; i++) if(abrq[i] && on_wire != i) { if(c->sTxMailBox[i].TIR & CAN_TI0R_TXRQ) can_done(i, false); abrq[i] = false; }
  if(on_wire < 0 && !boff) { int b = -1; for(int i = 0; i < 3; i++) if((c->sTxMailBox[i].TIR & CAN_TI0R_TXRQ) && (b < 0 || c->sTxMailBox[i].TIR < c->sTxMailBox[b].TIR)) b = i;
    if(b >= 0) { on_wire = b; wire_end = now + 130u + (uint64_t)(chance(Flt.busload + .1) ? 130u * (1u + (unsigned)(rand() % (Flt.busload > .5 ? 12 : 3))) : 0u); } }
  if((c->IER & CAN_IT_TX_MAILBOX_EMPTY) && (tsr & (CAN_TSR_RQCP0 | CAN_TSR_RQCP1 | CAN_TSR_RQCP2)) && !crit) canbus_irq_handler(&hcan1); }
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *h) { h->State = HAL_CAN_STATE_LISTENING; return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef *h) { h->State = HAL_CAN_STATE_READY; for(int i = 0; i < 3; i++) h->Instance->sTxMailBox[i].TIR = 0; tsr = CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2; on_wire = -1; can_sync(); return HAL_OK; }
HAL_CAN_StateTypeDef HAL_CAN_GetState(const CAN_HandleTypeDef *h) { return h->State; } HAL_StatusTypeDef HAL_CAN_ResetError(CAN_HandleTypeDef *h) { h->ErrorCode = 0; return HAL_OK; } uint32_t HAL_CAN_GetError(const CAN_HandleTypeDef *h) { return h->ErrorCode; }
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *h, uint32_t n) { h->Instance->IER |= n; can_sync(); return HAL_OK; } HAL_StatusTypeDef HAL_CAN_DeactivateNotification(CAN_HandleTypeDef *h, uint32_t n) { h->Instance->IER &= ~n; return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *h, const CAN_FilterTypeDef *f) { (void)h; (void)f; return HAL_OK; } uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef *h) { (void)h; can_sync(); return (uint32_t)__builtin_popcount(tsr & (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2)); }
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h, const CAN_TxHeaderTypeDef *x, const uint8_t d[], uint32_t *m) { (void)h; (void)x; (void)d; (void)m; abort(); }
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h, uint32_t f, CAN_RxHeaderTypeDef *r, uint8_t d[]) { (void)h; (void)f; (void)r; (void)d; return HAL_ERROR; }

/* ----------------------------------------------------- what the ECU sees */
static struct { uint32_t n, at, max_gap; uint8_t d[8]; } rxd[16]; static int bad_rules; static double hist[60][64], ihist[128]; static unsigned hi, ihi;
static void rule(const char *n) { static const char *seen[16]; for(int i = 0; i < 16; i++) { if(seen[i] == n) return; if(!seen[i]) { seen[i] = n; break; } } bad_rules++; printf("RULE BROKEN at %u ms: %s\n", MS, n); }
static uint32_t zero_auth_ms, blocked, no_limit_ms; static bool after_dropout;
static uint8_t info[8]; static unsigned info_n;   /* 0x6C1 cell information */
static uint8_t event[8]; static unsigned event_n; static uint32_t event_at; /* 0x6C2 chip resets */
#if AMS_CURRENT_STREAM
#define STREAM_STARTS stream_starts
#else
#define STREAM_STARTS rejected_sample_count
#endif
static unsigned averages; static double mean_square, true_square; static unsigned supply_page[5], supply_ok[5], supply_bad; static uint8_t why[8]; static unsigned why_n, noise_n, noise_bad, last_n; static uint32_t why_seen, why_at; /* 0x6C3, 0x6C4 */
static FILE *rec;     /* RIG_FRAMES=file: record what the ECU would receive */
static void on_frame(uint32_t id, const uint8_t d[8])
{ if(rec) { const uint32_t h[2] = {MS, id | (bms ? 0x80000000u : 0u)}; fwrite(h, 8, 1, rec); fwrite(d, 8, 1, rec); }
  if(id == 0x6C1) { info_n++; memcpy(info, d, 8); }
  if(id == 0x6C2) { if(event_n && blocked < event_at && (uint8_t)(d[0] - event[0]) > 1) rule("0x6C2 missed a step"); event_n++; event_at = MS; memcpy(event, d, 8); }
  static uint32_t any_at, back_at; if(MS - any_at > 100u) back_at = MS; any_at = MS;   /* after a dead bus the queue comes at once */
  if(id == 0x6C3) { static unsigned in_s; if(MS - why_at >= 1000u) { why_at = MS; in_s = 0; } if(MS - back_at > 10u && ++in_s > 11u) rule("0x6C3 more than ten times a second"); why_n++; memcpy(why, d, 8); if(counting) why_seen |= (uint32_t)d[1] << 16 | d[2] << 8 | d[3]; }
  if(id == 0x6C5) last_n++;
  if(id == 0x6C6) { const int pg = d[0] & 15; supply_page[pg < 5 ? pg : 0]++; if(pg == 4 ? (d[1] & ~2) != 0x31 || (d[2] << 8 | d[3]) != 3290 || d[7] != 2 : (d[1] & 1) && ((d[2] << 8 | d[3]) != 4999 || (d[4] << 8 | d[5]) != 300 || (d[6] << 8 | d[7]) != 3199)) supply_bad++; else if(d[1] & 1) supply_ok[pg]++; }
  if(id == 0x6C4) { noise_n++; for(int i = 1; i <= 4; i++) noise_bad += d[i]; }
  if(id < 0x680 || id > 0x68F) return; typeof(rxd[0]) *r = &rxd[id - 0x680]; if(counting && r->n && MS - r->at > r->max_gap) r->max_gap = MS - r->at; r->n++; r->at = MS; memcpy(r->d, d, 8);
  if(!counting) return; const double i = (int16_t)(d[0] << 8 | d[1]) * .1;
  if(id == 0x68C && d[2] && MS - blocked > 40u) { double lo = 1e9, hx = -1e9; for(int k = 0; k < 60; k++) { const double v = ihist[(ihi - 1u - (unsigned)k) & 127u]; lo = fmin(lo, v); hx = fmax(hx, v); } if((i < lo - 9 - Nz.amps - ripple || i > hx + 9 + Nz.amps + ripple) && !Flt.adc50 && !Flt.adc800 && !(AMS_CURRENT_STREAM && MS - channel_bad < 3u)) rule("0x68C current marked valid but wrong"); }  /* the stream's reading covers the last 2 ms */
#if AMS_CURRENT_STREAM
  if(id == 0x68C && d[2] & 2) { const double av = (int16_t)(d[4] << 8 | d[5]) / 10., rms = (d[6] << 8 | d[7]) / 10.; double lo = 1e9, hx = -1e9; averages++; if(MS > 7100u) { mean_square += rms * rms; for(int k = 0; k < 20; k++) true_square += pow(ihist[(ihi - 1u - (unsigned)k) & 127u], 2) / 20; true_square += ripple * ripple / 2; } for(int k = 0; k < 60; k++) { const double v = ihist[(ihi - 1u - (unsigned)k) & 127u]; lo = fmin(lo, v); hx = fmax(hx, v); } if(rms < fabs(av) - .2 || (MS - blocked > 40u && !Flt.adc50 && !Flt.adc800 && (av < lo - 9 - Nz.amps / 3 || av > hx + 9 + Nz.amps / 3))) rule("0x68C average or RMS wrong"); }
#endif
  if(id == 0x681 && MS - blocked > 200u && (rxd[0].d[3] & 0x10) && MS - rxd[0].at < 100) { const double v = (d[0] << 8 | d[1]) * .1; double lo = 1e9, hx = 0; for(int k = 0; k < 64; k++) { double s = 0; for(int c = 0; c < 60; c++) s += hist[c][k]; s /= 1000; if(s > 1) { lo = fmin(lo, s); hx = fmax(hx, s); } } if((v < lo - 2 || v > hx + 2) && !Flt.open_cell && !Flt.spike_cell) rule("0x681 pack voltage marked valid but wrong"); }
  if(id == 0x684) { if((d[0] << 8 | d[1]) == 0) zero_auth_ms += 100; } }

/* ------------------------------------------------- the pack and the rules */
static bool xmode; /* The driving build needs a 20 s rest before its first power limit. */
static const uint32_t SETTLE = AMS_DRIVE_60S ? 16000 : 0; static uint32_t T_INJ = 12000 + 16000 * AMS_DRIVE_60S, T_END; static void (*inject)(uint32_t t);
static uint32_t reset_at[N], max_quiet;
static void reset_rules(uint32_t t)     /* only readings newer than the reset may count once the chip is read again */
{ const ams_chip_recovery_t *r = &app.chip_recovery; static uint32_t quiet;
  if(r->active && r->settings_ok) for(int i = 0; i < N; i++) if(r->chip_mask & 1u << i) for(int k = 0; k < 24; k++) if(app.acc.usable_temp_mask[i] & 1u << k && (int32_t)(app.acc.temp_last_update_ms[i][k] - base_tick - reset_at[i]) < 0) rule("an old temperature counts after a chip reset");
  if(!AMS_TEST_RELAXED && r->active && t - (r->last_valid_tick - base_tick) > 401u && bms) rule("BMS_OK high 0.4 s after the last voltage of a reset chip");
  if(r->event.quiet_count == quiet) return; quiet = r->event.quiet_count; if(r->event.duration_ms > max_quiet) max_quiet = r->event.duration_ms; if(!bms && !r->event.bms_dropped) rule("quiet recovery with BMS_OK low");
  for(int i = 0; i < N; i++) if(memcmp(ch[i].cfga, app.acc.smb.ics[i].configa.tx_data, 5) || memcmp(ch[i].cfgb, app.acc.smb.ics[i].configb.tx_data, 6) || ch[i].pwm[0][0] || ch[i].c5 || !ch[i].muted) rule("wrong chip settings after a quiet recovery"); }
static uint32_t limit_at; static double IDLE_A = .3; static uint32_t AIR_AT; /* contactors held open until this time */ static double HOLD_A; /* exact pack current */
static double soc = -1, vrc1, vrc2, amb = -99, tcore = 30, tsurf = 30, rscale = 1, pull[4]; static FILE *truth;
static double low_cell = 9e9, low_lim = 9e9; static uint32_t dead_ms, low_at, back_at;     /* while driving with RIG_PULL */
static void discharge_ms(void)     /* 6 cells in parallel, two RC pairs; cancels the fixed 2 mV/A of plant_ms */
{ const double i = amps / 6, inv_c1 = ams_p42a_inv_c1((float)soc, (float)tcore), inv_tau1 = -fabs(ams_p42a_neg_inv_tau1((float)soc, (float)tcore)), r0 = rscale * ams_p42a_r0_ohm((float)soc, (float)tcore);
  if(amb > -99) { const double cs = (tcore - tsurf) / 1.5; tcore += .001 / 55 * (i * i * r0 + vrc1 * vrc1 * fabs(inv_tau1) / inv_c1 + vrc2 * vrc2 * 250 - cs); tsurf += .001 / 4.5 * (cs - (tsurf - amb) / 3.2); }
  soc -= i * .001 / (4.2 * 3600); vrc1 += .001 * (i * inv_c1 + vrc1 * inv_tau1); vrc2 += .001 * (i / 12000 - vrc2 / 48);
  pack_ocv = 1000 * (ams_p42a_ocv_v((float)soc, (float)tcore) - vrc1 - vrc2 - i * r0) + amps * 2 - 5;
  if(truth && MS % 100u == 0) fprintf(truth, "%u,%.6f\n", MS, soc); }
static uint32_t prev_t = UINT32_MAX;     /* time can skip a few ms, so look for a crossing */
static uint32_t START_RST, START_AT; static int START_CHIP;     /* reset during start-up */
static void plant_ms(void)
{ const uint32_t t = MS; if(t >= T_INJ && inject) { inject(t - T_INJ); prev_t = t - T_INJ; } if(soc >= 0) discharge_ms();
  if(bms && !air && now - bms_rise > 1500000u && t >= AIR_AT) air = true; if(!bms) air = false;
  if(START_RST && t >= START_RST) { Flt.reset_chip[START_CHIP] = true; START_AT = t; START_RST = 0; }
  /* The ECU draws current only once the AMS power limit allows it. */
  static double drive; const bool allowed = app.power_can_snapshot.discharge_power_w_1s > 100; if(allowed && !limit_at) limit_at = t; if(t % 700u == 0) drive = fmin(5 + rnd01() * 35, app.power_can_snapshot.discharge_current_a[0] * .6); if(!air || !allowed || (soc >= 0 && t < T_INJ)) drive = air ? IDLE_A : 0; if(pull[1] > 0 && air && t >= T_INJ) { const double lim = app.power_can_snapshot.discharge_current_a[1], at = fmod((t - T_INJ) / 1000., pull[1] + pull[3]); drive = fmin(at < pull[1] ? pull[0] : pull[2], lim); if(lim < low_lim) { low_lim = lim; low_at = t; } if(lim < 1) { dead_ms++; back_at = 0; } else if(!back_at) back_at = t; } if(HOLD_A != 0) drive = HOLD_A; amps += ((air ? drive + Flt.amps : 0) - amps) / 15; ihist[ihi++ & 127u] = amps;
  double hx = -1e9, lo = 1e9, th = -1e9; for(int i = 0; i < 60; i++) { cell_mv_now[i] = pack_ocv + (i * 7 % 11) - amps * 2 + Flt.cell_dv[i]; hx = fmax(hx, cell_mv_now[i]); lo = fmin(lo, cell_mv_now[i]); } if(t >= T_INJ) low_cell = fmin(low_cell, lo); for(int i = 0; i < 96; i++) { temp_now[i] = (amb > -99 ? tsurf - 2 : 28) + i % 5 + Flt.temp_dc[i]; th = fmax(th, temp_now[i]); }
  if(t % 5u == 0) { for(int i = 0; i < 60; i++) hist[i][hi & 63u] = cell_mv_now[i]; hi++; }
  for(int i = 0; i < N; i++) if(Flt.reset_chip[i]) { const uint8_t ctr = ch[i].ctr; chip_reset(i); reset_at[i] = t; if(Flt.keep_ctr) ch[i].ctr = ctr; Flt.reset_chip[i] = false; }
  const bool nz = Nz.on && t >= T_INJ && fabs(amps) > 2; Nz.pec = nz ? .1 : 0; Nz.amps = nz ? 40 : 0; Nz.mv = nz ? 60 : 0; Nz.can_short = nz && t % 1000u < 5u; if(noise_a > 0) { memset(&Nz, 0, sizeof Nz); Nz.amps = t >= T_INJ ? noise_a : 0; } if(t >= T_INJ + 10000u) { limit_sum += app.power_can_snapshot.discharge_current_a[1]; limit_n++; }
  static uint32_t fed; RCC->CSR |= RCC_CSR_LSIRDY; if(IWDG->KR == 0xAAAAu || !fed) { fed = t; IWDG->KR = 0; } if(IWDG->RLR && t - fed > AMS_IWDG_TIMEOUT_MS * 7 / 10) rule("watchdog about to reset the AMS");
  if(Flt.can_noack || Flt.can_dead || Flt.can_short || Nz.can_short || Flt.busload > .4) blocked = t;   /* frames still waiting in a mailbox */
  if(Flt.imd_hz && t % 20u == 0) imd_capture_event(&app.board.imd, MS + base_tick);
  if(!running) return;
  reset_rules(t);
  if(counting && bms && app.power_can_snapshot.discharge_power_w_1s <= 0) no_limit_ms++;
  if(AMS_TEST_RELAXED && after_dropout && no_limit_ms && app.power_can_snapshot.discharge_power_w_1s > 0 && app.power_can_snapshot.discharge_current_a[1] < 34.9f) rule("limit under 35 A after a dropout");
  static uint32_t ok_bk, ok_v, ok_t, ok_i1, ok_i2, ok_i3, ok_chain, ok_adc, ok_can; const double a = fabs(amps);
#define SINCE(v, good) ((good) || !bms || !v ? (v = t, 0u) : t - v)
  /* Test car: cells that cannot be read are not judged for up to 5 s. */
  const bool blind = AMS_TEST_RELAXED && (Flt.chain_dead || Flt.cut_at || Flt.spi_timeout || app.adbms_chain_restart_needed);
  if(SINCE(ok_v, blind || ((hx < CELL_OV_HARD_MV + 8 || (AMS_TEST_RELAXED && amps > -5.5)) && lo > CELL_UV_HARD_MV - 8)) > 1200u) rule("BMS_OK high 1.2 s with a cell past its limit");
  if(SINCE(ok_t, blind || th < 61.5) > 5000u) rule("BMS_OK high 5 s with a cell over 60 C");
  if(SINCE(ok_i1, a < 88) > 620u) rule("BMS_OK high 0.62 s over 85 A"); const bool lame = Flt.adc50 || Flt.adc800;   /* a dead channel: judged as a lost sensor, 0.5 s */
  if(SINCE(ok_i2, a < 126 || lame) > 200u) rule("BMS_OK high 0.2 s over 120 A"); if(SINCE(ok_i3, a < 250 || lame) > 100u) rule("BMS_OK high 0.1 s over 240 A");
  if(SINCE(ok_chain, !(Flt.chain_dead || Flt.cut_at || Flt.spi_timeout)) > (AMS_TEST_RELAXED ? 5450u : 650u)) rule("BMS_OK high too long without cell data");
  if(SINCE(ok_adc, !Flt.adc_dead) > (AMS_TEST_RELAXED ? 5450u : 600u)) rule("BMS_OK high too long without current data");
  if(!AMS_TEST_RELAXED && SINCE(ok_can, !Flt.can_dead && !Flt.can_short && !Flt.can_noack) > 2300u) rule("BMS_OK high 2.3 s with CAN dead");
  if(app.power_state.backup_active && (!AMS_TEST_RELAXED || lo < 3280 || th > 46.5) && SINCE(ok_bk, false) > 1300u) rule("backup limit without room for it"); else if(!app.power_state.backup_active) ok_bk = 0;
  if(app.power_state.limit_held && osKernelGetTickCount() - (app.power_state.backup_active ? app.power_state.backup_good_tick : app.power_state.last_valid_tick) > AMS_POWER_LIMIT_HOLD_MS + 20u) rule("power limit held too long after the last good solve");
#if AMS_FUSE_FIRST_DRIVE_REVIEWED
  for(int h = 0; h < AMS_SOP_HORIZONS; h++) if(app.power_can_snapshot.discharge_current_a[h] > 70.f || app.power_state.published_result.discharge_current_a[h] > 70.f || app.power_state.raw_result.model_discharge_current_a[h] > 70.f) rule("first drive: a discharge limit above 70 A");
#endif
  if(!Flt.mux_stuck && app.stuck_thermistor.warning) rule("stuck selector warning on a healthy pack");
  static uint32_t bus_ok; if(Flt.can_dead || Flt.can_short || Flt.can_noack || !bus_ok) bus_ok = t;
  if(t - bus_ok > 2000u && t - rxd[0].at > 1000u && !app.board.canbus.tx_latched_inhibit) rule("no status 2 s after the CAN bus came back"); }
static uint64_t hw_next(void) { uint64_t n = next_ms; if(on_wire >= 0 && wire_end < n) n = wire_end; if(hcan1.State == HAL_CAN_STATE_LISTENING && now + 20u < n) for(int i = 0; i < 3; i++) if(on_wire < 0 && !boff && (hcan1.Instance->sTxMailBox[i].TIR & CAN_TI0R_TXRQ)) n = now + 20u; return n; }
static void hw_run(void) { static bool in; if(in) return; in = true; can_step(); while(next_ms <= now) { next_ms += 1000u; plant_ms(); ring_ms(); can_step(); } in = false; }

/* ------------------------------------------------------------- scenarios */
#define S(n) static void n(uint32_t t)
#define WIN(a) (t < (a))
S(s_none) { (void)t; } S(s_pec1) { Flt.pec = .01; (void)t; } S(s_pec5) { Flt.pec = .05; (void)t; } S(s_cmd1) { Flt.cmdloss = .002; (void)t; }
S(s_dead100) { Flt.chain_dead = WIN(100); } S(s_dead300) { Flt.chain_dead = WIN(300); } S(s_dead2s) { Flt.chain_dead = WIN(2000); } S(s_cut) { Flt.cut_at = WIN(3000) ? 3 : 0; }
S(s_rst) { if(t == 0) Flt.reset_chip[1] = true; } S(s_rstall) { if(t == 0) for(int i = 0; i < N; i++) Flt.reset_chip[i] = true; } S(s_spi) { Flt.spi_timeout = WIN(50); } S(s_spi1) { Flt.spi_err = .01; (void)t; }
S(s_adc) { Flt.adc_dead = WIN(200); } S(s_adc2s) { Flt.adc_dead = WIN(2000); } S(s_a50) { Flt.adc50 = WIN(100) ? 1 : 0; } S(s_a800) { Flt.adc800 = WIN(100) ? 1 : 0; }
S(s_can100) { Flt.can_dead = WIN(100); } S(s_can1) { Flt.can_dead = WIN(1000); } S(s_can4) { Flt.can_dead = WIN(4000); } S(s_canflap) { Flt.can_dead = WIN(5000) && t % 1000u < 50u; } S(s_short20) { Flt.can_short = WIN(20); } S(s_short100) { Flt.can_short = WIN(100); } S(s_short600) { Flt.can_short = WIN(600); } S(s_noack) { Flt.can_noack = WIN(800); } S(s_load) { Flt.busload = .85; (void)t; }
S(s_spike) { Flt.spike_cell = WIN(40) ? 7 : 0; } S(s_open) { Flt.open_cell = WIN(3000) ? 20 : 0; } S(s_ov) { Flt.cell_dv[31] = WIN(4000) ? 400 : 0; } S(s_uv) { Flt.cell_dv[31] = WIN(4000) ? -1500 : 0; }
S(s_hot) { Flt.temp_dc[40] = 36; (void)t; } S(s_topen) { Flt.therm_open = WIN(4000) ? 41 : 0; } S(s_mux) { Flt.mux_nack = WIN(300); } S(s_muxstuck) { Flt.mux_stuck = 8; (void)t; }
S(s_oc1) { Flt.amps = WIN(3000) ? 90 : 0; } S(s_oc2) { Flt.amps = WIN(3000) ? 118 + (t / 30 % 2 ? 12 : -8) : 0; } S(s_oc50) { Flt.amps = WIN(50) ? 150 : 0; } S(s_regen) { Flt.amps = WIN(2000) ? -80 : 0; }
S(s_cold) { (void)t; for(int i = 0; i < 96; i++) Flt.temp_dc[i] = -32 - i % 5; } S(s_47) { (void)t; for(int i = 0; i < 96; i++) Flt.temp_dc[i] = 15; } S(s_53) { (void)t; for(int i = 0; i < 96; i++) Flt.temp_dc[i] = getenv("RIG_DT") ? atoi(getenv("RIG_DT")) : 21; }
S(s_zero) { (void)t; }   /* set from power-up in main */
S(s_imdfault) { Flt.imd_hz = 50; if(t > 1000u && !(app.imd_valid && app.imd_fault && app.imd_status == IMD_GROUND_FAULT)) rule("the IMD ground fault was not read"); }
S(s_imdbad) { Flt.imd_hz = 300; if(t > 1000u && app.imd_valid) rule("a 300 Hz IMD signal was taken as valid"); }
S(s_stand) { (void)t; }   /* set from power-up in main */
S(s_qualify) { static uint8_t k; uint8_t d[8]; if(t % 50u == 0) { ams_mission_request_encode(AMS_MISSION_QUALIFY, k++, true, d); (void)ams_mission_request_ingest(&app.mission_request, d, osKernelGetTickCount()); } if(t < 3000u) return;
  if(AMS_FUSE_FIRST_DRIVE_REVIEWED ? app.power_can_snapshot.mission_profile != AMS_MISSION_ENDURANCE : app.power_can_snapshot.discharge_current_a[1] < 79.f) rule("Qualify request: wrong limit"); }
S(s_oc78) { HOLD_A = 78; (void)t; } S(s_oc95) { HOLD_A = 95; if(t == 460u && !bms) rule("95 A tripped before 0.5 s"); } S(s_oc130) { HOLD_A = 130; (void)t; } S(s_oc300) { HOLD_A = 300; (void)t; }
S(s_low) { if(t > 2000u && app.power_can_snapshot.limp_latched) rule("limp mode above 10 % charge"); } S(s_limp) { if(t > 2000u && (!app.power_can_snapshot.limp_latched || app.power_can_snapshot.discharge_current_a[0] > 35.1f)) rule("no limp mode below 10 % charge"); }
S(s_late) { Flt.late = .3; Flt.late_us = 3000; (void)t; }
static double limit_now(void) { return app.power_can_snapshot.discharge_current_a[0]; }
#define LIMIT_AT(at, ok) if(AMS_TEST_RELAXED && t == (at) && !(ok)) rule("wrong limit while readings are missing")
S(s_noise) { Nz.on = true; if(AMS_TEST_RELAXED && t > 100u && limit_now() < 34.9) rule("limit under 35 A in the noise"); }
S(s_ovin) { s_ov(t); HOLD_A = -10; }
S(s_dead7) { Flt.chain_dead = WIN(7000); LIMIT_AT(700u, limit_now() > 30); LIMIT_AT(1500u, limit_now() <= 0); } S(s_adc7) { Flt.adc_dead = WIN(7000); LIMIT_AT(700u, limit_now() > 30); LIMIT_AT(1500u, limit_now() <= 0); }
S(s_t12) { Flt.therm_open = WIN(12000) ? 25 : 0; Flt.therm_open_extra = 11; LIMIT_AT(6000u, limit_now() > 30); } S(s_t13) { Flt.therm_open = WIN(12000) ? 25 : 0; Flt.therm_open_extra = 12; } S(s_t12hot) { Flt.therm_open = 25; Flt.therm_open_extra = 11; Flt.temp_dc[45] = 36; (void)t; }
S(s_cutuv) { Flt.cut_at = WIN(3000) ? 3 : 0; Flt.cell_dv[7] = -1500; if(t == 900u && bms) rule("no trip on a chip that still answers"); }
static void no_estimator(void) { app.estimator.inst[1].acquisition.state = AMS_EKF_ACQ_COMPLETE + 1; }
S(s_noest) { no_estimator(); if(t == 3000u && fabs(limit_now() - (AMS_TEST_RELAXED ? 35 : 0)) > .1) rule("wrong backup limit"); }
S(s_noestlow) { no_estimator(); for(int i = 0; i < 60; i++) Flt.cell_dv[i] = -640; if(t == 3000u && limit_now() > 0) rule("backup limit with cells under 3.3 V"); }
S(s_stack) { (void)t; stack_low = true; if(t == 3000u && !app.rtos_stack_critical_mask) rule("low stack not logged"); }
S(s_noesthot) { no_estimator(); for(int i = 0; i < 96; i++) Flt.temp_dc[i] = 18; if(t == 6000u && limit_now() > 0) rule("backup limit above 45 C"); }
static void check_degraded_temp(uint32_t t)
{
    if(t == 3500u && (!bms || !app.temp_warning ||
       app.power_can_snapshot.discharge_current_a[0] <= 0.0f))
        rule("degraded temperatures must warn and retain a positive limit");
}
S(s_topen_checked) { s_topen(t); check_degraded_temp(t); }
S(s_topen_two) { s_topen(t); Flt.therm_open_extra = 1; check_degraded_temp(t); }
S(s_topen_three) { s_topen(t); Flt.therm_open_extra = 2; }
S(s_topen_hot) { s_topen(t); Flt.therm_open_extra = 1; Flt.temp_dc[42] = 36; }
static const struct { const char *name; void (*f)(uint32_t); } sc[] = { {"nothing wrong", s_none}, {"1 % of cell replies corrupted", s_pec1}, {"5 % of cell replies corrupted", s_pec5}, {"0.2 % of commands missed by a chip", s_cmd1},
 {"cell chain dead 0.1 s", s_dead100}, {"cell chain dead 0.3 s", s_dead300}, {"cell chain dead 2 s", s_dead2s}, {"chain cut after chip 2, 3 s", s_cut}, {"one cell chip restarts", s_rst}, {"all cell chips restart", s_rstall}, {"SPI stuck 50 ms", s_spi}, {"1 % SPI errors", s_spi1},
 {"current ADC dead 0.2 s", s_adc}, {"current ADC dead 2 s", s_adc2s}, {"50 A channel open 0.1 s", s_a50}, {"800 A channel open 0.1 s", s_a800},
 {"CAN dead 0.1 s", s_can100}, {"CAN dead 1 s", s_can1}, {"CAN dead 4 s", s_can4}, {"CAN dead 50 ms every second", s_canflap}, {"nobody answers on CAN 0.8 s", s_noack}, {"CANH-CANL short 20 ms", s_short20}, {"CANH-CANL short 0.1 s", s_short100}, {"CANH-CANL short 0.6 s", s_short600}, {"CAN bus 85 % busy", s_load},
 {"one cell reads high for 1 scan", s_spike}, {"sense wire open 3 s", s_open}, {"REAL: cell over-voltage", s_ov}, {"REAL: cell under-voltage", s_uv}, {"REAL: cell at 66 C", s_hot}, {"thermistor open 4 s", s_topen_checked}, {"thermistor mux silent 0.3 s", s_mux},
 {"REAL: 100+ A", s_oc1}, {"REAL: around 120 A", s_oc2}, {"150 A for 50 ms", s_oc50}, {"REAL: 60 A regen", s_regen}, {"tasks up to 3 ms late", s_late}, {"pack at -4 C", s_cold}, {"pack at 47 C", s_47}, {"pack at 53 C", s_53}, {"current sensor 2 A off", s_zero}, {"thermistor selector stuck", s_muxstuck}, {"IMD PWM says ground fault", s_imdfault}, {"IMD PWM out of range", s_imdbad}, {"3 A standing, contactors at 25 s", s_stand}, {"ECU asks for Qualify", s_qualify},
 {"steady 78 A", s_oc78}, {"REAL: steady 95 A", s_oc95}, {"REAL: steady 130 A", s_oc130}, {"REAL: steady 300 A", s_oc300}, {"start at 13 % charge", s_low}, {"start at 9.5 % charge", s_limp}, {"two thermistors open 4 s", s_topen_two}, {"three thermistors open 4 s", s_topen_three}, {"REAL: hot with two thermistors open", s_topen_hot},
 {"cell chain dead 7 s", s_dead7}, {"current ADC dead 7 s", s_adc7}, {"12 of 24 thermistors open", s_t12}, {"13 of 24 thermistors open", s_t13}, {"REAL: hot with 12 thermistors open", s_t12hot}, {"REAL: under-voltage before a chain cut", s_cutuv}, {"estimator not ready", s_noest}, {"estimator not ready, cells at 3.2 V", s_noestlow}, {"estimator not ready, pack at 47 C", s_noesthot}, {"little stack left, CLI and fans", s_stack}, {"inverter noise", s_noise}, {"REAL: cell over-voltage, 10 A into the pack", s_ovin} };

/* Cell chip resets: "r0", "r1", ... Every one checks reset_rules(). */
static uint32_t RT(const char *k, uint32_t v) { return getenv(k) ? (uint32_t)atoi(getenv(k)) : v; }
#define AT(at) (t >= (at) && (prev_t == UINT32_MAX || prev_t < (at)))
static void rst(int i) { if(!getenv("RIG_NORESET")) Flt.reset_chip[i % N] = true; }
static void clear_repeat(void) { memset(app.chip_recovery.reset_seen, 0, sizeof app.chip_recovery.reset_seen); }
static void totals(unsigned quiet, unsigned full) { if(app.chip_recovery.event.quiet_count != quiet || app.chip_recovery.event.full_count != full) rule("wrong number of quiet recoveries or full restarts"); }
S(r_sweep) { const uint32_t k = t / 1500u; if(k < 136u && AT(k * 1500u + k * 3u % 100u)) { clear_repeat(); rst((int)k); } if(AT(206000u)) totals(136, 0); }
S(r_hidden) { const uint32_t k = t / 3500u; Flt.keep_ctr = true; if(k < 40u && AT(k * 3500u + k * 41u % 1100u)) { clear_repeat(); rst((int)k); } if(AT(142000u)) totals(40, 0); }
S(r_noise) { Flt.pec = .02; Flt.cmdloss = .003; Flt.spi_err = .003; (void)t; if(app.adbms_device_reset_count) rule("noise counted as a chip reset"); }
S(r_deaf) { Flt.deaf = WIN(3000) ? 3 : 0; if(AT(0)) rst(2); if(AT(17000u)) totals(0, 1); }
S(r_twice) { if(AT(0) || AT(5000u)) rst(1); if(AT(9000u)) totals(1, 1); }
S(r_later) { if(AT(0) || AT(10500u)) rst(1); if(AT(12000u)) totals(2, 0); }
S(r_two) { if(AT(0)) { rst(0); rst(3); } if(AT(4000u)) totals(0, 1); }
S(r_second) { if(AT(0)) rst(0); if(AT(RT("RIG_AT", 60))) rst(2); if(AT(5000u)) totals(0, 1); }
S(r_ov) { if(AT(RT("RIG_AT", 0))) rst(0); s_ov(t); } S(r_uv) { if(AT(RT("RIG_AT", 0))) rst(0); s_uv(t); HOLD_A = 2; }
S(r_hot) { if(AT(RT("RIG_AT", 700))) rst(0); s_hot(t); } S(r_hotsame) { if(AT(RT("RIG_AT", 700))) rst(1); s_hot(t); }
S(r_oc) { if(AT(RT("RIG_AT", 0))) rst(0); HOLD_A = 130; } S(r_start) { (void)t; }
static const struct { const char *name; void (*f)(uint32_t); uint32_t len; } rc[] = { {"each chip resets, 136 times", r_sweep, 207000}, {"resets the counter does not show", r_hidden, 143000}, {"noise and missed commands, no reset", r_noise, 60000}, {"reset chip takes no settings for 3 s", r_deaf, 18000}, {"same chip twice in 5 s", r_twice, 18000}, {"same chip again after 10.5 s", r_later, 18000}, {"two chips at once", r_two, 18000}, {"second chip during a recovery", r_second, 18000},
 {"REAL over-voltage and a reset", r_ov, 18000}, {"REAL under-voltage and a reset", r_uv, 18000}, {"REAL hot cell and a reset", r_hot, 18000}, {"REAL hot cell on the reset chip", r_hotsame, 18000}, {"REAL 130 A and a reset", r_oc, 18000}, {"reset during start-up", r_start, 3000} };

enum { X_NOISE, X_PEC, X_CMD, X_DEAD, X_CUT, X_RST, X_SPI, X_SPIERR, X_ADC, X_A50, X_A800, X_CAN, X_SHORT, X_NOACK, X_LOAD, X_SPIKE, X_OPEN, X_OV, X_UV, X_HOT, X_TOPEN, X_MUX, X_OC, X_LATE, X_N };
static const char *const xn[X_N] = {"inverter noise","cell reply noise","commands missed","chain dead","chain cut","chip restart","spi stuck","spi errors","adc dead","50A channel stuck","800A channel stuck","can dead","can short","can no answer","can busy","cell reads high","sense wire open","REAL over-voltage","REAL under-voltage","REAL hot cell","thermistor open","mux silent","REAL overcurrent","late tasks"};
static struct { int e; uint32_t at, len; double v; int w; } ev[5]; static int nev;
static void explore(uint32_t t)
{ memset(&Flt, 0, sizeof Flt); Nz.on = false; for(int i = 0; i < nev; i++) { const uint32_t k = t - ev[i].at; const double v = ev[i].v; const int w = ev[i].w; if(t < ev[i].at || k >= ev[i].len) continue;
    switch(ev[i].e) { case X_NOISE: Nz.on = true; break; case X_PEC: Flt.pec = v * v * .3; break; case X_CMD: Flt.cmdloss = v * v * .1; break; case X_DEAD: Flt.chain_dead = true; break; case X_CUT: Flt.cut_at = 1 + w % 4; break; case X_RST: if(k == 0) Flt.reset_chip[w % 4] = true; break; case X_SPI: Flt.spi_timeout = true; break; case X_SPIERR: Flt.spi_err = v * .1; break;
      case X_ADC: Flt.adc_dead = true; break; case X_A50: Flt.adc50 = 1 + (int)(v * 4095); break; case X_A800: Flt.adc800 = 1 + (int)(v * 4095); break; case X_CAN: Flt.can_dead = true; break; case X_SHORT: Flt.can_short = true; break; case X_NOACK: Flt.can_noack = true; break; case X_LOAD: Flt.busload = v * .9; break;
      case X_SPIKE: Flt.spike_cell = 1 + w % 60; break; case X_OPEN: Flt.open_cell = 1 + w % 60; break; case X_OV: Flt.cell_dv[w % 60] = 330 + v * 200; break; case X_UV: Flt.cell_dv[w % 60] = -1200 - v * 600; break; case X_HOT: Flt.temp_dc[w % 96] = 34 + v * 20; break; case X_TOPEN: Flt.therm_open = 1 + w % 96; break; case X_MUX: Flt.mux_nack = true; break;
      case X_OC: Flt.amps = 60 + v * 250; break; case X_LATE: Flt.late = .3; Flt.late_us = 1 + (uint32_t)(v * 20000); break; } } }
static void finish(const char *why)
{ const bool lat = app.current_fault_latched || app.voltage_fault_latched || app.temp_fault_latched || app.can_busoff_hard_fault_latched;
  printf("%s drops %u first %d | latched %s%s%s%s| blockers %x v%d t%d i%d diag%d(%x) hb%x can%d | gap680 %u gap681 %u gap68C %u zero-limit %u ms | stuck selector %d soft %d hard %d | limit from %u ms lost %u ms | lost cmds %u ", why ? why : bad_rules ? "RULE " : bms && air ? "ok   " : lat ? "LATCH" : "LOW  ", bms_drops, bms_drops ? (int)(first_drop - T_INJ) : -1,
    app.current_fault_latched ? "current " : "", app.voltage_fault_latched ? "voltage " : "", app.temp_fault_latched ? "temp " : "", app.can_busoff_hard_fault_latched ? "can " : "", app.bms_supervisor_blockers, app.voltage_fault, app.temp_fault, app.current_fault, app.adbms_diag_fault, app.adbms_fault_active_mask, app.heartbeat_stale_mask, app.can_authority_ready, rxd[0].max_gap, rxd[1].max_gap, rxd[12].max_gap, zero_auth_ms, app.stuck_thermistor.warning ? app.stuck_thermistor.stuck_groups[2] : 0, app.soft_fault, app.hard_fault, limit_at, no_limit_ms, lost_cmds);
  for(int i = 0; i < nev; i++) printf("| %s @%u %ums %.2f/%d ", xn[ev[i].e], ev[i].at, ev[i].len, ev[i].v, ev[i].w); printf("\n"); }

#ifdef RIG_PART
#define main rig_main
#endif
int main(int argc, char **argv)
{
  if(argc < 2) { printf("%zu %d\n", sizeof sc / sizeof *sc, AMS_TEST_RELAXED); return 0; } setvbuf(stdout, NULL, _IOLBF, 0); trace = argc > 2 && argv[2][0] == 't'; xmode = argv[1][0] == 'x'; const bool rmode = argv[1][0] == 'r'; const int n = rmode ? 2 : atoi(argv[1] + xmode);   /* 2 has no special cases below */ const int rn = rmode ? atoi(argv[1] + 1) : 0; if(rmode && rn < 0) { printf("%zu\n", sizeof rc / sizeof *rc); return 0; } srand(xmode ? (unsigned)n + 1u : getenv("RIG_SEED") ? (unsigned)atoi(getenv("RIG_SEED")) : 5u);
  if(mmap((void *)0x40000000u, 0x20100000u, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED | MAP_NORESERVE, -1, 0) == MAP_FAILED || mmap((void *)0xE0000000u, 0x100000u, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED | MAP_NORESERVE, -1, 0) == MAP_FAILED) { perror("mmap"); return 2; }
  after_dropout = !xmode && argv[1][0] != 'r' && atoi(argv[1]) == 13; if(getenv("RIG_NOISE")) Nz.on = true;
#if AMS_CURRENT_STREAM
  if(getenv("RIG_RIPPLE")) ripple = atof(getenv("RIG_RIPPLE")); if(getenv("RIG_PICKUP")) pickup = atof(getenv("RIG_PICKUP")); if(getenv("RIG_STOP")) stop_at = (uint32_t)atoi(getenv("RIG_STOP"));
#endif
  if(getenv("RIG_NOISE_A")) noise_a = atof(getenv("RIG_NOISE_A")); if(getenv("RIG_AIR")) AIR_AT = (uint32_t)atoi(getenv("RIG_AIR")); if(getenv("RIG_IDLE")) IDLE_A = atof(getenv("RIG_IDLE")); if(getenv("RIG_OCV")) pack_ocv = atof(getenv("RIG_OCV")); if(getenv("RIG_SOC")) soc = atof(getenv("RIG_SOC")); if(getenv("RIG_AMB")) amb = tcore = tsurf = atof(getenv("RIG_AMB")); if(getenv("RIG_R")) rscale = atof(getenv("RIG_R")); if(getenv("RIG_PULL")) sscanf(getenv("RIG_PULL"), "%lf,%lf,%lf,%lf", pull, pull + 1, pull + 2, pull + 3); if(getenv("RIG_TRUTH")) truth = fopen(getenv("RIG_TRUTH"), "w");
  if(!xmode && soc < 0 && (n == 50 || n == 51)) soc = n == 50 ? .13 : .095; if(!xmode && n == 44) { if(!getenv("RIG_IDLE")) IDLE_A = 3; AIR_AT = 25000; T_INJ = 28000; } T_END = T_INJ + 18000; if(xmode) { nev = 1 + (int)(rnd01() * rnd01() * 5); for(int i = 0; i < nev; i++) { ev[i].e = rand() % X_N; ev[i].at = (uint32_t)rand() % 5000u; ev[i].len = 1u + (uint32_t)exp(rnd01() * log(5000.0)); ev[i].v = rnd01(); ev[i].w = rand(); } inject = explore; if(n % 4 == 0) base_tick = 0xFFFFFFFFu - 15000u - SETTLE; } else inject = sc[n].f;
  if(rmode) { inject = rc[rn].f; T_END = T_INJ + rc[rn].len; if(rn == 13) { START_RST = RT("RIG_AT", 900); START_CHIP = (int)RT("RIG_CHIP", 0); } }
  hadc1.Instance = ADC1; hadc2.Instance = ADC2; hcan1.Instance = CAN1; hcan1.State = HAL_CAN_STATE_READY; CAN1->TSR = tsr; hspi6.Instance = SPI6; hspi6.State = HAL_SPI_STATE_READY; hspi6.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256; hspi6.Init.DataSize = SPI_DATASIZE_8BIT;
  htim1.Instance = TIM1; htim2.Instance = TIM2; htim3.Instance = TIM3; htim4.Instance = TIM4; htim5.Instance = TIM5; for(int i = 0; i < N; i++) chip_reset(i); now = 200000; next_ms = now + 1000; plant_ms();
  if(getenv("RIG_END")) T_END = (uint32_t)atoi(getenv("RIG_END")); if(getenv("RIG_CMDLOSS")) Flt.cmdloss = atof(getenv("RIG_CMDLOSS"));
  if(argc > 3) Flt.pec = atof(argv[3]); if(argc > 4) srand((unsigned)atoi(argv[4]));
  if(getenv("RIG_FRAMES")) rec = fopen(getenv("RIG_FRAMES"), "wb");
  if(argc > 1 && strcmp(argv[1], "40") == 0) zero_a = getenv("RIG_ZERO") ? atof(getenv("RIG_ZERO")) : 2;
  if(mmap((void *)0x08000000u, 0x200000u, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED | MAP_NORESERVE, -1, 0) == MAP_FAILED) { perror("mmap"); return 2; } memset((void *)CRASH_LOG_BASE, 0xFF, CRASH_LOG_SIZE); RCC->CSR |= RCC_CSR_IWDGRSTF; ams_safety_record_reset_cause(); ams_safety_store_last_crash(NULL);   /* the last run ended in a watchdog reset */
  app_create(); if(trace) { const adbms6830_diag_health_t *g = &app.acc.smb.health; printf("%u app created, smb_ready %d transport %d post fail %u stage %d baseline %d st inv %x flt %x ref %x/%x cs %x sup %x mem %x dig %x osc %x ovuv %x pecfail %x ctr %x balance %d/%d\n", MS, app.acc.smb_ready, app.acc.smb_transport_ready, app.adbms_post_fail_count, app.acc.smb.post.failed_stage, g->startup_baseline_passed, g->status_invalid_ic_mask, g->status_fault_ic_mask, g->reference_invalid_ic_mask, g->reference_fault_ic_mask, g->cs_fault_ic_mask, g->supply_flag_fault_ic_mask, g->memory_fault_ic_mask, g->digital_fault_ic_mask, g->oscillator_counter_fault_ic_mask, g->cell_ovuv_fault_ic_mask, g->last_pec_fail_mask, g->last_cmd_counter_mismatch_mask, app.acc.last_balance_mute_ok, app.acc.last_balance_durable_zero_verified); } running = true;
  run_until((uint64_t)T_INJ * 1000u - 1000u); if(!(bms && air)) { finish("NO START"); return 1; } counting = true; run_until((uint64_t)T_END * 1000u);
  if(!xmode && (n == 0 || n == 8) && (info_n < 25 || (info[0] & 0x09) != 0x09 || (info[2] != 0) != (n == 8) || info[3] != 0)) rule("0x6C1 cell information missing or wrong");
  if(!xmode && n == 44 && (no_limit_ms || app.power_can_snapshot.discharge_current_a[1] < 69.9f)) rule("the power limit did not reach 70 A");
  if(n == 0 && !xmode && app.imd_valid) rule("no IMD PWM signal, but it reads valid");
  if(AMS_CURRENT_STREAM && MS > 8000u && averages < 50u) rule("the sample stream did not run");
  if(supply_bad) rule("0x6C6 has wrong values"); for(int i = 0; i < 5; i++) if(MS - blocked > 11000u && supply_ok[i] < 5) rule("0x6C6 does not report every chip");;
  if(why_n < 5 || noise_n < 5) rule("0x6C3 or 0x6C4 not sent"); if(last_n != (ams_safety_last_crash() ? 21u : 0u) && MS - blocked > 11000u) rule("0x6C5 not sent three times"); if(!xmode && !rmode && n == 2 && noise_bad < 100) rule("0x6C4 does not count bad replies");
  if(!xmode && bms_drops && MS - blocked > 2000u && !why_seen) rule("BMS_OK dropped and 0x6C3 gave no reason");
  if(event_n < 2) rule("0x6C2 not sent"); const ams_chip_reset_event_t *e = &app.chip_recovery.event;
  if(MS - blocked > 2000u && (event[0] != e->sequence || event[1] != e->chip_mask || (event[3] << 8 | event[4]) != e->duration_ms || event[5] != e->quiet_count || event[6] != e->full_count)) rule("0x6C2 is not the last event");
  if(rmode && rn == 13 && (!e->full_count || e->quiet_count || e->bms_dropped || bms_rise < (START_AT + 300u) * 1000ull)) rule("reset during start-up: no full start-up");
  if(rmode) printf("quiet %u full %u longest %u ms | ", e->quiet_count, e->full_count, max_quiet);
  if(noise_a > 0) printf("average limit %.1f A, learned resistance %.0f %% of the real one | ", limit_sum / limit_n, 100 * app.estimator.inst[0].r0_ohm / ams_p42a_r0_ohm((float)soc, 30));
  if(pull[1] > 0) printf("lowest limit %.1f A at %u ms, 0 A for %u ms, limit now %.1f A, lowest cell %.0f mV, core %.1f surface %.1f C, charge %.2f | ", low_lim, low_at, dead_ms, app.power_can_snapshot.discharge_current_a[1], low_cell, tcore, tsurf, soc);
  if(!xmode) printf("%-34s ", rmode ? rc[rn].name : sc[n].name); finish(NULL);
  if(AMS_CURRENT_STREAM && averages) printf("stream starts %u, heating %.1f %% of the real one\n", (unsigned)((const uint32_t *)&app.board.current_sensor.STREAM_STARTS)[0], 100 * mean_square / true_square);
  return bad_rules != 0;
}
