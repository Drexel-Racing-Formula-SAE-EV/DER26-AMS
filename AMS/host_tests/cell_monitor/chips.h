/*
 * chips.h
 * Author: Mahad Faisal* (2026)
 *
 * The simulated chain of ADBMS6830 chips with their muxes and sensors. The fault rig and
 * the test of the library alone (library_test.c) use it. Who includes it has before:
 *   N and CHIPS_MAX, now (us), MS, trace, chance(), rnd01(), Flt, Nz, cell_mv_now[]
 *   and sensor_code(g), the code of thermistor g.
 */
typedef struct { uint8_t cfga[6], cfgb[6], pwm[2][6], comm[6], mux[3]; uint8_t ctr; bool muted, snapped, conv; uint64_t conv_at, aux_at; uint8_t aux_ch; int16_t cell[16], snap_cell[16], aux[4]; uint8_t c4, c5; uint8_t ovuv[4]; } chip_t;
static chip_t ch[CHIPS_MAX]; static bool wire_tests; static uint8_t cell_pull[CHIPS_MAX], aux_pull[CHIPS_MAX];     /* cell_monitor/record.c: the currents of the open wire tests */
static uint64_t link_at; static unsigned wake_pulses; static unsigned lost_cmds, bad_pec;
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
      if(s >= 0) { const int g = i * 24 + s; if(Flt.therm_open && g + 1 >= Flt.therm_open && g + 1 <= Flt.therm_open + Flt.therm_open_extra) code = mvcode(5); else code = (int16_t)(sensor_code(g) + g * 53 % 161 - 80);     /* 1 % part tolerance */ } if(wire_tests && aux_pull[i]) code = (int16_t)(code + (aux_pull[i] == 1 ? -700 : 700)); c->aux[m] = code; } }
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

/* A chip select goes up: each pulse wakes one more chip. */
static void chain_pulse(void) { if(now - link_at > 6500u) wake_pulses = 0; wake_pulses++; link_at = now; }

/* One frame on the wire. rx is NULL for a frame that only sends. */
static void chain_frame(const uint8_t *tx, uint8_t *rx, uint16_t n)
{
  if(now - link_at > 6500u) wake_pulses = 0; if(wake_pulses < N) { lost_cmds++; if(rx) memset(rx, 0xFF, n); return; }
  link_at = now; wake_pulses = N; if(n < 4) { if(rx) memset(rx, 0xFF, n); return; }
  const uint16_t cmd = (uint16_t)(tx[0] << 8 | tx[1]); uint8_t t[2] = {tx[0], tx[1]}; const uint16_t pec = Pec15_Calc(2, t); const bool good = tx[2] == pec >> 8 && tx[3] == (pec & 255);
  if(rx) memset(rx, 0xFF, n); if(!good) { if(trace) printf("%u bad command PEC %04x\n", MS, cmd); return; }
  const bool poll = tx[0] == 7 && (tx[1] >= 0x18 && tx[1] <= 0x1F); bool gone = false;
  for(int i = 0; i < N; i++) { if(!chain_ok(i) || gone) { gone = true; continue; } if(chance(Flt.cmdloss)) continue;
    if(rx && !poll) { if(4 + 8 * i + 8 > n) continue; uint8_t *p = rx + 4 + 8 * i; chip_read(i, cmd, p); p[6] = (uint8_t)(ch[i].ctr << 2); const uint16_t q = pec10_calc(1, 6, p); p[6] |= (uint8_t)(q >> 8); p[7] = (uint8_t)q; if(chance(Flt.pec + Nz.pec)) { p[rand() % 8] ^= (uint8_t)(1u << (rand() % 8)); bad_pec++; } }
    else { const bool wr = n >= 4 + 8 * N && cmd != 0x0723; const uint8_t *w = wr ? tx + 4 + 8 * (N - 1 - i) : NULL; chip_cmd(i, cmd, w); } }
  if(poll && rx) { bool busy = false; for(int i = 0; i < N; i++) busy |= ch[i].aux_at > now; for(int k = 4; k < n; k++) rx[k] = busy ? 0 : 0xFF; }
}
