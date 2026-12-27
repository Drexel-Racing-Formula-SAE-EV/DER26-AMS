/* ams_race_energy.c with the real current window: the hour of a race, regeneration, missing
 * cells, bad current samples, a late start and the two CAN messages.
 * Author: Mahad Faisal* (2026) */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "logic/cells/ams_race_energy.h"

#define CHECK(x) do { if(!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); exit(1); } } while(0)
void vPortEnterCritical(void) {}
void vPortExitCritical(void) {}
uint8_t accumulator_configured_smb_count(const accumulator_t *dev) { (void)dev; return NSMBS; }

static ams_current_window_accumulator_t window;
static ams_measurement_snapshot_t m;
static ams_race_energy_t race;
static uint32_t ms, calibration;
static double true_out_As, true_in_As, true_out_J, true_in_J;
static bool bms, sample_ok, cells_ok;

static double pack_volts(double amps) { return (NSMBS * NCELLS) * (3.8 - (0.0025 * amps)); }

static void start(uint32_t at)
{
    ms = at;
    calibration = 2u;
    true_out_As = true_in_As = true_out_J = true_in_J = 0.0;
    bms = false;
    sample_ok = cells_ok = true;
    memset(&race, 0, sizeof(race));
    memset(&m, 0, sizeof(m));
    ams_current_window_init(&window, ms);
}

/* 100 ms: five current samples, then a scan, as on the car. */
static void scan(double amps)
{
    for(unsigned i = 0u; i < 5u; i++)
    {
        ms += 20u;
        ams_current_window_update(&window, ms, (float)amps, (float)amps, sample_ok || (i != 2u), true, calibration);
    }
    const double joule = amps * pack_volts(amps) * 0.1;
    if(amps > 0.0) { true_out_As += amps * 0.1; true_out_J += joule; }
    else { true_in_As -= amps * 0.1; true_in_J -= joule; }
    (void)ams_current_window_rotate(&window, ms, &m.current);
    m.sequence = (m.sequence == UINT32_MAX) ? 1u : (m.sequence + 1u);
    m.acquisition_start_tick = ms - 30u;
    m.voltage_complete_tick = ms;
    m.validity_flags = AMS_MEAS_BALANCE_RECOVERED;
    for(unsigned s = 0u; s < NSMBS; s++)
    {
        m.cell_usable_mask[s] = (uint16_t)((1u << NCELLS) - 1u);
        for(unsigned c = 0u; c < NCELLS; c++)
        {
            m.cell_mv[s][c] = (uint16_t)lround(1000.0 * pack_volts(amps) / (NSMBS * NCELLS));
            m.cell_age_ms[s][c] = 5u;
        }
    }
    if(!cells_ok) m.cell_age_ms[NSMBS - 1u][3] = 100u;    /* an old value of one cell */
    ams_race_energy_update(&race, &m, bms);
}

static void scans(unsigned n, double amps) { while(n-- != 0u) scan(amps); }
static bool near(double a, double b, double part) { return fabs(a - b) <= (fabs(b) * part) + 1.0e-9; }

int main(void)
{
    uint8_t a[8], b[8];

    /* An hour with regeneration and a driver change, over the end of the tick counter. */
    start(UINT32_MAX - 600000u);
    scans(20u, 0.0);
    CHECK(race.state == AMS_RACE_ENERGY_COUNTING);
    bms = true;
    for(unsigned lap = 0u; lap < 22u; lap++)
    {
        for(unsigned i = 0u; i < 40u; i++) { scans(18u, 40.0); scans(10u, 1.0); scans(12u, -10.0); }
        if(lap == 10u) { bms = false; scans(1800u, 0.5); bms = true; }   /* 3 minutes, electronics only */
    }
    CHECK(race.state == AMS_RACE_ENERGY_COUNTING && race.estimated_ms == 0u);
    CHECK(near(race.discharged_Ah, true_out_As / 3600.0, 0.002));
    CHECK(near(race.returned_Ah, true_in_As / 3600.0, 0.01));
    CHECK(near(race.discharged_Wh, true_out_J / 3600.0, 0.003));
    CHECK(near(race.returned_Wh, true_in_J / 3600.0, 0.02));
    printf("one hour: %.1f Wh out (true %.1f), %.1f Wh back (true %.1f), %.3f Ah out (true %.3f)\n",
           race.discharged_Wh, true_out_J / 3600.0, race.returned_Wh, true_in_J / 3600.0,
           race.discharged_Ah, true_out_As / 3600.0);

    /* The CAN messages. */
    ams_race_energy_encode(&race, false, 21u, ms, a);
    ams_race_energy_encode(&race, true, 21u, ms, b);
    CHECK(a[0] == (0x50u | AMS_RACE_ENERGY_COUNTING) && b[0] == 0x50u && b[1] == 0u && b[2] == 2u);
    CHECK((((unsigned)a[1] << 8) | a[2]) == (ms - race.start_tick) / 1000u);
    CHECK((((unsigned)a[3] << 16) | ((unsigned)a[4] << 8) | a[5]) == (unsigned)(race.discharged_Wh * 100.0));
    CHECK((((unsigned)a[6] << 8) | a[7]) == (unsigned)(race.returned_Wh * 10.0));
    CHECK((((unsigned)b[3] << 16) | ((unsigned)b[4] << 8) | b[5]) == (unsigned)(race.discharged_Ah * 10000.0));
    CHECK((((unsigned)b[6] << 8) | b[7]) == (unsigned)(race.returned_Ah * 1000.0));
    ams_race_energy_encode(&race, false, 0u, ms + 1001u, a);
    CHECK(a[0] == AMS_RACE_ENERGY_STALE);

    /* The same scan again changes nothing. */
    ams_race_energy_t before = race;
    ams_race_energy_update(&race, &m, bms);
    CHECK(memcmp(&before, &race, sizeof(race)) == 0);

    /* Half a second without one cell: the charge stays exact and nothing is estimated. */
    start(1000u);
    scans(3u, 0.0);
    bms = true;
    scans(10u, 50.0);
    cells_ok = false;
    scans(5u, 50.0);
    CHECK(near(race.discharged_Ah, 10.0 * 50.0 * 0.1 / 3600.0, 0.03));     /* waits */
    cells_ok = true;
    scans(10u, 50.0);
    CHECK(race.state == AMS_RACE_ENERGY_COUNTING && race.estimated_ms == 0u);
    CHECK(near(race.discharged_Ah, true_out_As / 3600.0, 0.03));

    /* Three seconds: the charge is still exact, the energy is counted with a full pack. */
    before = race;
    cells_ok = false;
    scans(30u, 50.0);
    ams_race_energy_encode(&race, false, 0u, ms, a);
    CHECK((a[0] & 15u) == AMS_RACE_ENERGY_STALE);
    cells_ok = true;
    scan(50.0);
    CHECK(race.state == AMS_RACE_ENERGY_COUNTING && race.estimated_ms == 3100u);
    CHECK(near(race.discharged_Ah - before.discharged_Ah, 3.1 * 50.0 / 3600.0, 0.001));
    CHECK(near(race.discharged_Wh - before.discharged_Wh, 3.1 * 50.0 * 4.2 * NSMBS * NCELLS / 3600.0, 0.001));

    /* A bad current sample: never less than was used, and only that scan. */
    before = race;
    sample_ok = false;
    scan(30.0);
    sample_ok = true;
    CHECK(race.estimated_ms == before.estimated_ms + 100u);
    CHECK(near(race.discharged_Ah - before.discharged_Ah, CURRENT_DISCHARGE_TRIP_A * 0.1 / 3600.0, 0.001));
    scan(30.0);
    CHECK(race.estimated_ms == before.estimated_ms + 100u);
    /* The same while a cell is missing too: found at the next complete scan. */
    before = race;
    sample_ok = cells_ok = false;
    scan(30.0);
    sample_ok = cells_ok = true;
    scan(30.0);
    CHECK(race.estimated_ms == before.estimated_ms + 200u);
    CHECK(race.discharged_Ah - before.discharged_Ah > 0.2 * 30.0 / 3600.0);

    /* Many short gaps are only counted too high. One long gap breaks it for good. */
    for(unsigned i = 0u; i < 300u; i++) { sample_ok = false; scan(30.0); sample_ok = true; scan(30.0); }
    CHECK(race.state == AMS_RACE_ENERGY_COUNTING && race.estimated_ms > 30000u);
    CHECK(race.discharged_Ah > true_out_As / 3600.0);
    ams_race_energy_encode(&race, true, 0u, ms, b);
    CHECK((b[0] & 15u) == 0u && b[1] == (race.estimated_ms + 999u) / 1000u);
    sample_ok = false;
    scans(100u, 30.0);
    CHECK(race.state == AMS_RACE_ENERGY_COUNTING);
    scan(30.0);
    CHECK(race.state == AMS_RACE_ENERGY_BROKEN && race.reason == AMS_RACE_ENERGY_LONG_GAP);
    sample_ok = true;
    before = race;
    scans(20u, 30.0);
    CHECK(memcmp(&before, &race, sizeof(race)) == 0);
    ams_race_energy_encode(&race, true, 0u, ms + 5000u, b);
    CHECK((b[0] & 15u) == AMS_RACE_ENERGY_LONG_GAP);
    ams_race_energy_encode(&race, false, 0u, ms + 5000u, a);
    CHECK((a[0] & 15u) == AMS_RACE_ENERGY_BROKEN);

    /* No complete reading before the relays can close. */
    start(0u);
    cells_ok = false;
    scans(5u, 0.0);
    CHECK(race.state == AMS_RACE_ENERGY_WAITING);
    bms = true;
    scan(0.0);
    CHECK(race.state == AMS_RACE_ENERGY_BROKEN && race.reason == AMS_RACE_ENERGY_LATE_START);

    /* Not calibrated: does not start. Another calibration later: broken. */
    start(0u);
    calibration = 0u;
    scans(5u, 0.0);
    CHECK(race.state == AMS_RACE_ENERGY_WAITING);
    calibration = 2u;
    scans(5u, 0.0);
    CHECK(race.state == AMS_RACE_ENERGY_COUNTING);
    calibration = 3u;
    scans(2u, 0.0);
    CHECK(race.state == AMS_RACE_ENERGY_BROKEN && race.reason == AMS_RACE_ENERGY_CALIBRATION_CHANGED);

    /* Balancing: that scan is not used. */
    start(0u);
    scans(3u, 0.0);
    before = race;
    m.sequence++;
    m.voltage_complete_tick += 100u;
    m.validity_flags |= AMS_MEAS_BALANCE_WAS_ACTIVE;
    ams_race_energy_update(&race, &m, false);
    CHECK(race.last_tick == before.last_tick && race.state == AMS_RACE_ENERGY_COUNTING);

    /* A time stamp that goes back, and a total that is not a number. */
    for(unsigned i = 0u; i < 2u; i++)
    {
        start(5000u);
        scans(3u, 0.0);
        m.sequence++;
        m.voltage_complete_tick += (i == 0u) ? (uint32_t)-200 : 100u;
        m.acquisition_start_tick = m.voltage_complete_tick - 30u;
        if(i == 1u) m.current.total_charge_As = NAN;
        ams_race_energy_update(&race, &m, false);
        CHECK(race.state == AMS_RACE_ENERGY_BROKEN && race.reason == AMS_RACE_ENERGY_BAD_COUNT);
    }
    ams_race_energy_update(NULL, &m, false);
    puts("PASS race energy: an hour, regeneration, missing cells and samples, late start, CAN messages");
    return 0;
}
