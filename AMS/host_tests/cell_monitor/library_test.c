/*
 * library_test.c
 * Author: Mahad Faisal* (2026)
 *
 * The cell monitor library alone on a PC: its own files, the simulated chips and nothing
 * else of the AMS. Runs with 1, 4 and 5 chips.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "drivers/cell_monitor/adbms6830_functions.h"

#define CHIPS_MAX 5
static int chain = 1;
#define N chain
#define MS ((unsigned)(now / 1000u))
#define ADG728_U2_ADDR 0x4Cu
#define ADG728_U3_ADDR 0x4Du
#define ADG728_U4_ADDR 0x4Eu
static uint64_t now = 1000000;
static const bool trace = true;
static struct { double pec, cmdloss; bool chain_dead, mux_nack; int cut_at, open_cell, spike_cell, therm_open, therm_open_extra, mux_stuck, deaf; } Flt;
static struct { double pec, mv; } Nz;
static double cell_mv_now[15 * CHIPS_MAX];
static double rnd01(void) { return rand() / (double)RAND_MAX; }
static bool chance(double p) { return p > 0 && rnd01() < p; }
static int16_t sensor_code(int g) { return (int16_t)(5000 + 37 * g); }
#include "chips.h"

static unsigned failures, frames, locks;
#define CHECK(x) do { if(!(x)) { printf("FAIL %d chips, line %d: %s\n", chain, __LINE__, #x); failures++; } } while(0)

/* ---------------------------------------------------- the board: 13 small functions */
static bool selected;
static ams_spi_status_t spi_open(void *c, ams_spi_profile_t p, bool own) { (void)c; (void)p; (void)own; CHECK(locks != 0u); return AMS_SPI_OK; }
static ams_spi_status_t spi_select(void *c, bool on) { (void)c; if(selected && !on) chain_pulse(); selected = on; return AMS_SPI_OK; }
static ams_spi_result_t spi_transfer(void *c, uint8_t *tx, uint8_t *rx, uint16_t n, uint32_t ms)
{
    (void)c; (void)ms;
    CHECK(selected);
    now += n * 19u;
    frames++;
    chain_frame(tx, rx, n);
    return (ams_spi_result_t){AMS_SPI_OK, AMS_SPI_WIRE_COMPLETE};
}
static ams_spi_status_t spi_close(void *c, ams_spi_status_t s) { (void)c; (void)s; CHECK(!selected); return AMS_SPI_OK; }
static void *end(void *board, unsigned e) { (void)e; return board; }
static uint32_t frame_timeout(void *b, uint16_t n) { (void)b; return 2u + n / 50u; }
static uint32_t frame_min(void *b, uint16_t n) { (void)b; return n * 18u; }
static bool lock(void *b, uint32_t ms) { (void)b; (void)ms; locks++; return true; }
static void unlock(void *b) { (void)b; CHECK(locks != 0u); locks--; }
static uint32_t now_ms(void *b) { (void)b; return MS; }
static cell_result_t wait_us(void *b, uint16_t us) { (void)b; now += us; return CELL_OK; }
static bool timer_ready(void *b) { (void)b; return true; }
static uint64_t timer_from;
static void timer_start(void *b) { (void)b; timer_from = now; }
static uint32_t timer_us(void *b) { (void)b; return (uint32_t)(now - timer_from); }
static const cell_port_t port = {
    .spi = {spi_open, spi_select, spi_transfer, spi_close}, .end = end,
    .frame_timeout_ms = frame_timeout, .frame_min_us = frame_min, .lock = lock, .unlock = unlock,
    .now_ms = now_ms, .stamp_ms = now_ms, .wait_us = wait_us,
    .timer_ready = timer_ready, .timer_start = timer_start, .timer_us = timer_us
};
static cell_result_t long_wait(void *c, uint32_t us) { (void)c; now += us; return CELL_OK; }
static uint32_t clock_us(void *c) { (void)c; return (uint32_t)now; }

static adbms6830_driver_t dev;
static adbms6830_asic ics[CHIPS_MAX];
static char board;

static cell_config_t settings(void)
{
    return (cell_config_t){.chips = (uint8_t)chain, .chain_length = (uint8_t)chain, .cells_per_chip = 15u,
        .end = STRING_A, .filter = 3u, .read_tries = 3u, .aux_test = true, .thermistor_wire_test = true,
        .power_on_test = true, .aux_max_difference_mv = 20u, .thermistor_wire_min_mv = 10u,
        .thermistor_wire_return_mv = 20u};
}

static cell_result_t start(cell_config_t with)
{
    memset(&Flt, 0, sizeof Flt);
    for(int i = 0; i < chain; i++) chip_reset(i);
    for(int g = 0; g < 15 * chain; g++) cell_mv_now[g] = 3600 + 7 * g;
    now += 3000000u;
    const cell_result_t result = adBms6830_init(&dev, &with, ics, CHIPS_MAX, &port, &board);
    adbms6830_bind_runtime_hooks(&dev, long_wait, clock_us, NULL);
    return result;
}

static cell_result_t read_cells(void)
{
    cell_result_t r = adbms6830_prepare_reference(&dev);
    if(r == CELL_OK) r = adbms6830_start_adc_cell_voltage_measurement(&dev);
    if(r == CELL_OK) r = adbms6830_wait_cooperative(&dev, 9000u);
    return r == CELL_OK ? adbms6830_read_cell_voltage_products(&dev, false, false) : r;
}

static const uint16_t cells15 = 0x7FFFu;
static int cell_mv(int g) { return (int)lrint(dev.ics[g / 15].cell.c_codes[g % 15] * 0.15 + 1500); }

static void test_start(void)
{
    CHECK(start(settings()) == CELL_OK);
    CHECK(dev.monitored_cell_count == 15u);
    CHECK(adbms6830_verify_config_readback(&dev) == CELL_OK);
    CHECK(adbms6830_establish_diagnostic_baseline(&dev) == CELL_OK);
    CHECK(adbms6830_run_startup_post(&dev) == CELL_OK && dev.post.passed);

    cell_config_t wrong = settings();
    wrong.chips = CHIPS_MAX + 1u;
    CHECK(start(wrong) == CELL_ERROR);
    wrong = settings(); wrong.read_tries = 0u;
    CHECK(start(wrong) == CELL_ERROR);
    wrong = settings(); wrong.cells_per_chip = 0u;
    CHECK(start(wrong) == CELL_ERROR);
    wrong = settings(); wrong.chain_length = wrong.chips - 1u;
    CHECK(start(wrong) == CELL_ERROR);
}

static void test_cells(void)
{
    CHECK(start(settings()) == CELL_OK);
    CHECK(read_cells() == CELL_OK);
    for(int g = 0; g < 15 * chain; g++) CHECK(abs(cell_mv(g) - (3600 + 7 * g)) <= 1);
    for(int i = 0; i < chain; i++) CHECK((dev.last_cell_updated_mask[i] & cells15) == cells15);

    /* No answer: an error, and no cell counts as read. */
    Flt.chain_dead = true;
    CHECK(read_cells() != CELL_OK);
    for(int i = 0; i < chain; i++) CHECK(dev.last_cell_updated_mask[i] == 0u);
    Flt.chain_dead = false;
    CHECK(read_cells() != CELL_OK);     /* the counters show that commands were lost */
    CHECK(read_cells() == CELL_OK);

    /* Damaged replies are read again, and never let a wrong value through. */
    Flt.pec = 0.05;
    for(int k = 0; k < 200; k++)
    {
        const bool ok = read_cells() == CELL_OK;
        for(int g = 0; g < 15 * chain; g++)
            if(dev.last_cell_updated_mask[g / 15] & (1u << (g % 15))) CHECK(abs(cell_mv(g) - (3600 + 7 * g)) <= 1);
            else CHECK(!ok);
    }
    Flt.pec = 0;

    /* The last chip is cut off. Always an error; with use_part_of_chain the others still count. */
    if(chain > 1)
        for(int part = 0; part < 2; part++)
        {
            cell_config_t with = settings();
            with.use_part_of_chain = part != 0;
            CHECK(start(with) == CELL_OK);
            CHECK(read_cells() == CELL_OK);
            Flt.cut_at = chain;
            CHECK(read_cells() != CELL_OK);
            CHECK(((dev.last_cell_updated_mask[0] & cells15) == cells15) == (part != 0));
            CHECK((dev.last_cell_updated_mask[chain - 1] & cells15) == 0u);
        }
}

static void test_temperatures(void)
{
    CHECK(start(settings()) == CELL_OK);
    for(uint8_t s = 0u; s < ADBMS6830_TEMP_SENSOR_COUNT; s++)
    {
        now += 10000u;
        CHECK(mux_set_channel(&dev, s) == 0);
        now += 3000u;
        CHECK(mux_read_gpio_voltage(&dev, s) == 0);
        for(int i = 0; i < chain; i++)
        {
            const int g = i * 24 + s;
            CHECK(dev.last_temp_updated_mask[i] & (1u << s));
            CHECK(dev.ics[i].temp.raw[s] == sensor_code(g) + g * 53 % 161 - 80);
            CHECK(dev.temp_capture_tick_ms[i][s] + 5u >= MS);     /* says when it was taken */
        }
    }
    /* A mux that does not answer gives an error, not the sensor from before. */
    Flt.mux_nack = true;
    CHECK(mux_set_channel(&dev, 3u) != 0);
    CHECK(mux_read_gpio_voltage(&dev, 3u) != 0);
}

static void test_balancing(void)
{
    CHECK(start(settings()) == CELL_OK);
    for(int i = 0; i < chain; i++) dev.ics[i].PwmA.pwma[i] = 8u;
    CHECK(adbms6830_mute_checked(&dev) == CELL_OK);
    CHECK(adbms6830_wrcfgb_checked_reason(&dev, ADBMS6830_CFGB_WRITE_BALANCE_APPLY) == CELL_OK);
    CHECK(adbms6830_write_pwm_checked(&dev) == CELL_OK);
    CHECK(adbms6830_verify_balance_readback(&dev) == CELL_OK);
    CHECK(adbms6830_unmute_checked(&dev) == CELL_OK);
    for(int i = 0; i < chain; i++)
    {
        CHECK(!ch[i].muted);
        CHECK(((ch[i].pwm[0][i / 2] >> (i % 2 * 4)) & 15u) == 8u);
    }
    /* A chip that takes no settings is found by the read-back. */
    for(int i = 0; i < chain; i++) dev.ics[i].PwmA.pwma[i] = 0u;
    Flt.deaf = chain;
    CHECK(adbms6830_write_pwm_checked(&dev) == CELL_OK);
    CHECK(adbms6830_verify_balance_readback(&dev) != CELL_OK);
    CHECK(dev.health.balance_mismatch_mask == 1u << (chain - 1));
}

static void test_reset(void)
{
    CHECK(start(settings()) == CELL_OK);
    CHECK(read_cells() == CELL_OK);
    chip_reset(chain - 1);
    (void)read_cells();
    CHECK(dev.health.suspect_reset_mask != 0u);
    CHECK(adbms6830_confirm_resets(&dev) == 1u << (chain - 1));
    CHECK(adbms6830_wrcfga_checked(&dev) == CELL_OK);
    CHECK(adbms6830_wrcfgb_checked_reason(&dev, ADBMS6830_CFGB_WRITE_BALANCE_CLEAR) == CELL_OK);
    CHECK(adbms6830_clear_chip_flags(&dev, (uint8_t)(chain - 1)) == CELL_OK);
    CHECK(adbms6830_verify_config_readback(&dev) == CELL_OK);
    now += 5000u;
    CHECK(read_cells() == CELL_OK);
}

/* A test that is switched off sends nothing. */
static void test_tests_off(void)
{
    cell_config_t with = settings();
    with.power_on_test = with.aux_test = with.thermistor_wire_test = false;
    CHECK(start(with) == CELL_OK);
    const unsigned before = frames;
    bool complete = false;
    CHECK(adbms6830_run_startup_post(&dev) == CELL_OK);
    CHECK(adbms6830_run_aux2_redundancy(&dev, 0u) == CELL_OK);
    CHECK(adbms6830_thermistor_open_wire_step(&dev, 0u, &complete) == CELL_OK && complete);
    CHECK(adbms6830_run_s_periodic_diagnostic(&dev) == CELL_OK);
    CHECK(frames == before);
}

int main(void)
{
    static const int lengths[] = {1, 4, 5};
    for(unsigned k = 0u; k < 3u; k++)
    {
        chain = lengths[k];
        srand(1);
        test_start(); test_cells(); test_temperatures(); test_balancing(); test_reset(); test_tests_off();
        CHECK(locks == 0u);
    }
    printf("%s cell monitor library with 1, 4 and 5 chips: %u frames\n", failures ? "FAIL" : "PASS", frames);
    return failures != 0u;
}
