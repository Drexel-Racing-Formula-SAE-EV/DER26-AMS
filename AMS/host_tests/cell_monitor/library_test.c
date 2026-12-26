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
#include "drivers/cell_monitor/cell_monitor.h"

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

static const cell_waits_t waits = {long_wait, clock_us, NULL};
static cell_balance_t balance;

static cell_result_t start(cell_config_t with)
{
    bool usable = true;
    memset(&Flt, 0, sizeof Flt);
    for(int i = 0; i < chain; i++) chip_reset(i);
    for(int g = 0; g < 15 * chain; g++) cell_mv_now[g] = 3600 + 7 * g;
    now += 3000000u;
    const cell_result_t result = cell_start(&dev, &with, ics, CHIPS_MAX, &port, &board, &waits, &usable);
    CHECK(usable == (result == CELL_OK));
    return result;
}

static cell_result_t read_cells(void) { return cell_read_cells(&dev, NULL); }

static const uint16_t cells15 = 0x7FFFu;
static int cell_mv(int g) { return (int)lrint(dev.ics[g / 15].cell.c_codes[g % 15] * 0.15 + 1500); }

static void test_start(void)
{
    CHECK(start(settings()) == CELL_OK);
    CHECK(dev.monitored_cell_count == 15u);
    CHECK(dev.post.passed);
    CHECK(cell_check_settings(&dev) == CELL_OK);
    CHECK(cell_settings_wanted(&dev) == cell_settings_found(&dev));
    CHECK(cell_start_status(&dev) == CELL_OK);
    now += 20000u;
    CHECK(cell_finish_status(&dev) == CELL_OK && cell_status_complete(&dev) && cell_status_good(&dev));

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
    for(uint8_t position = 0u; position < 8u; position++)
    {
        now += 10000u;
        const unsigned from = MS;
        CHECK(cell_select_thermistors(&dev, position) == CELL_OK);
        CHECK(cell_read_thermistors(&dev) == CELL_OK);
        for(int i = 0; i < chain; i++)
        {
            CHECK(dev.last_temp_updated_mask[i] == 0x010101u << position);
            for(int s = position; s < 24; s += 8)
            {
                const int g = i * 24 + s;
                CHECK(dev.ics[i].temp.raw[s] == sensor_code(g) + g * 53 % 161 - 80);
                CHECK(dev.temp_capture_tick_ms[i][s] >= from && dev.temp_capture_tick_ms[i][s] <= MS);
            }
        }
    }
    CHECK(cell_read_thermistors(&dev) != CELL_OK);     /* a selection is good for one reading */
    /* An open sensor reads near 0 V, and the ones next to it stay right. */
    Flt.therm_open = 24 * chain;
    CHECK(cell_select_thermistors(&dev, 7u) == CELL_OK && cell_read_thermistors(&dev) == CELL_OK);
    CHECK(dev.ics[chain - 1].temp.raw[23] < -9900 && dev.ics[chain - 1].temp.raw[15] > 0);
    Flt.therm_open = 0;
    /* A mux that does not answer gives an error, not the sensor from before. */
    Flt.mux_nack = true;
    CHECK(cell_select_thermistors(&dev, 3u) != CELL_OK);
    CHECK(cell_read_thermistors(&dev) != CELL_OK);
    for(int i = 0; i < chain; i++) CHECK(dev.last_temp_updated_mask[i] == 0u);
}

static bool cell_is_on(int chip, int cell)
{
    return !ch[chip].muted && (((ch[chip].pwm[cell / 12][cell % 12 / 2] >> (cell % 2 * 4)) & 15u) != 0u);
}

static void test_balancing(void)
{
    uint16_t cells[CHIPS_MAX];
    CHECK(start(settings()) == CELL_OK);
    for(int i = 0; i < chain; i++) cells[i] = (uint16_t)(0x4001u << i % 2);
    for(int failing = 0; failing < 2; failing++)
    {
        /* The second time the last chip takes no settings: the read-back finds it. */
        Flt.deaf = failing ? chain : 0;
        CHECK((cell_set_balancing(&dev, cells, 5u, &balance) == CELL_OK) == !failing);
        CHECK(balance.on == !failing && !balance.off_checked);
        for(int i = 0; i < chain; i++)
            for(int c = 0; c < 15; c++) CHECK(cell_is_on(i, c) == (!failing && ((cells[i] >> c) & 1u)));
        Flt.deaf = 0;
        CHECK(cell_stop_balancing(&dev, &balance) == CELL_OK);
        CHECK(balance.muted && balance.off_checked && !balance.on);
        for(int i = 0; i < chain; i++)
        {
            CHECK(ch[i].muted);
            for(int k = 0; k < 6; k++) CHECK(ch[i].pwm[0][k] == 0u);
        }
    }
    CHECK(cell_set_balancing(&dev, cells, 5u, &balance) == CELL_OK);
    Flt.chain_dead = true;
    CHECK(cell_stop_balancing(&dev, &balance) != CELL_OK && !balance.off_checked);
}

static void test_reset(void)
{
    CHECK(start(settings()) == CELL_OK);
    CHECK(read_cells() == CELL_OK);
    chip_reset(chain - 1);
    (void)read_cells();
    CHECK(cell_health(&dev)->suspect_reset_mask != 0u);
    CHECK(cell_find_resets(&dev) == 1u << (chain - 1));
    CHECK(cell_restore_chip(&dev, (uint8_t)(chain - 1), &balance) == CELL_OK && balance.off_checked);
    now += 5000u;
    CHECK(read_cells() == CELL_OK);
}

static void test_self_tests(void)
{
    CHECK(start(settings()) == CELL_OK);
    CHECK(cell_select_thermistors(&dev, 2u) == CELL_OK && cell_read_thermistors(&dev) == CELL_OK);
    CHECK(cell_self_test(&dev, CELL_TEST_AUX, 2u) == CELL_OK);
    wire_tests = true;
    CHECK(cell_self_test(&dev, CELL_TEST_THERMISTOR_WIRE, 2u) == CELL_OK);
    CHECK(cell_self_test(&dev, CELL_TEST_CELL_WIRES, 0u) == CELL_OK);
    CHECK(dev.health.open_wire_fault_ic_mask == 0u);
    /* With no change under the test current the wire counts as open. */
    wire_tests = false;
    CHECK(cell_self_test(&dev, CELL_TEST_THERMISTOR_WIRE, 2u) != CELL_OK);
    CHECK(cell_self_test(&dev, CELL_TEST_CELL_WIRES, 0u) != CELL_OK);
}

/* A test that is switched off sends nothing. */
static void test_tests_off(void)
{
    cell_config_t with = settings();
    with.power_on_test = with.aux_test = with.thermistor_wire_test = false;
    CHECK(start(with) == CELL_OK);
    const unsigned before = frames;
    bool complete = false;
    CHECK(cell_self_test(&dev, CELL_TEST_AUX, 0u) == CELL_OK);
    CHECK(cell_self_test(&dev, CELL_TEST_THERMISTOR_WIRE, 0u) == CELL_OK);
    CHECK(cell_self_test_step(&dev, 0u, &complete) == CELL_OK && complete);
    CHECK(cell_self_test(&dev, CELL_TEST_SECOND_CONVERTER, 0u) == CELL_OK);
    CHECK(frames == before);
}

int main(void)
{
    static const int lengths[] = {1, 4, 5};
    for(unsigned k = 0u; k < 3u; k++)
    {
        chain = lengths[k];
        srand(1);
        test_start(); test_cells(); test_temperatures(); test_balancing(); test_reset(); test_self_tests(); test_tests_off();
        CHECK(locks == 0u);
    }
    printf("%s cell monitor library with 1, 4 and 5 chips: %u frames\n", failures ? "FAIL" : "PASS", frames);
    return failures != 0u;
}
