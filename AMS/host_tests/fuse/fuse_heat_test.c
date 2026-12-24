/*
 * fuse_heat_test.c
 * Author: Mahad Faisal* (2026)
 *
 * Tests for the new fuse heat model. The reference here is written separately
 * in double precision and searches for each limit instead of using the
 * firmware's formula.
 */
#include "logic/current/ams_fuse_heat.h"
#include "logic/current/ams_fuse_observer.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(expr) do { \
    if(!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
        return false; \
    } \
} while(0)

#define N AMS_FUSE_HEAT_STAGES
static ams_sop_config_t cfg;

typedef struct { double tau, weight; } stage_t;
/* Same melt curve, but the slowest stage is forced to 300 s (fits within 2%).
 * The curve stops at 100 s, so the real fuse could behave like this. */
static const stage_t SLOW_FUSE[N] = {
    {0.0079791, 1.70535e-6}, {0.43280, 4.59411e-6},
    {7.3080, 1.73022e-5}, {300.0, 7.00799e-5}};
static stage_t fitted[N];

static double derate(double cell_c)
{
    static const double t[] = {25, 40, 60, 80, 100, 125};
    static const double f[] = {1.0, 0.97, 0.93, 0.89, 0.85, 0.80};
    const double fuse_c = cell_c + 15.0;
    if(fuse_c <= t[0]) return f[0];
    for(unsigned i = 1u; i < 6u; i++)
        if(fuse_c <= t[i])
            return f[i - 1u] + (f[i] - f[i - 1u]) * (fuse_c - t[i - 1u]) /
                               (t[i] - t[i - 1u]);
    return f[5];
}

static double rated_heat(void)
{
    double sum = 0.0;
    for(unsigned i = 0u; i < N; i++) sum += fitted[i].weight;
    return sum * 6400.0;
}

/* Heat of a fuse after `s` seconds at a constant current. */
static double heat_after(const stage_t fuse[N], const double x[N],
                         double amps, double s, double out[N])
{
    double sum = 0.0;
    for(unsigned i = 0u; i < N; i++)
    {
        const double keep = exp(-s / fuse[i].tau);
        const double y = x[i] * keep +
                         fuse[i].weight * amps * amps * (1.0 - keep);
        if(out != NULL) out[i] = y;
        sum += y;
    }
    return sum;
}

static ams_fuse_heat_input_t reading(uint32_t tick, float amps,
                                     float uncertainty, float cell_c)
{
    return (ams_fuse_heat_input_t){ .rms_a = amps,
        .uncertainty_a = uncertainty, .hottest_cell_c = cell_c,
        .tick_ms = tick, .current_valid = true, .temperature_valid = true };
}

static bool same(double a, double b, double tolerance)
{
    return fabs(a - b) <= tolerance;
}

static bool test_melt_curve(void)
{
    static const float amps[] = {154.0f, 168.0f, 180.9f, 192.8f, 219.2f,
        249.2f, 274.9f, 300.8f, 350.9f, 411.1f, 458.9f, 500.2f, 576.6f,
        652.8f, 705.8f, 752.5f, 800.0f, 850.0f};
    const double cold[N] = {0.0};
    ams_fuse_observer_config_t old;
    ams_fuse_observer_default_config(&old);
    for(unsigned p = 0u; p < sizeof(amps) / sizeof(amps[0]); p++)
    {
        const double melt_s =
            (double)ams_fuse_typical_melt_time_s(&old, amps[p], NULL);
        /* heat goes with current squared */
        const double error = 1.0 /
            sqrt(heat_after(fitted, cold, (double)amps[p], melt_s, NULL)) - 1.0;
        CHECK(fabs(error) < 0.02);
        CHECK(fabs(1.0 / sqrt(heat_after(SLOW_FUSE, cold, (double)amps[p],
                                         melt_s, NULL)) - 1.0) < 0.02);
    }
    return true;
}

static bool test_steady_70a(void)
{
    static const float cell_c[] = {10.0f, 30.0f, 45.0f};
    for(unsigned c = 0u; c < 3u; c++)
    {
        ams_fuse_heat_t m = {0};
        const double rating = 80.0 * derate((double)cell_c[c]) - 5.0;
        for(uint32_t t = 0u; t <= 36000000u; t += 100u)
        {
            const ams_fuse_heat_input_t in = reading(t, 70.0f, 5.0f, cell_c[c]);
            ams_fuse_heat_update(&m, &cfg, &in);
            for(unsigned h = 0u; h < AMS_SOP_HORIZONS; h++)
            {
                CHECK((double)m.discharge_limit_a[h] >= fmin(rating,
                      (double)cfg.discharge_current_max_a[h]) - 0.01);
                CHECK(m.charge_limit_a[h] == cfg.charge_current_max_a[h]);
            }
        }
        const double steady = pow(75.0 / (80.0 * derate((double)cell_c[c])), 2.0);
        CHECK(same((double)m.heat, steady, 0.001));
        printf("  70 A for 10 h, fuse %.0f C: heat %.0f%%, lowest %.0f/%.0f/%.0f/%.0f A\n",
               (double)cell_c[c] + 15.0, (double)m.peak_heat * 100.0,
               (double)m.lowest_discharge_limit_a[0],
               (double)m.lowest_discharge_limit_a[1],
               (double)m.lowest_discharge_limit_a[2],
               (double)m.lowest_discharge_limit_a[3]);
    }
    return true;
}

/* A made-up lap: hard pulls, coasting and regen, changing every 0.5 s. */
static float lap_current(uint32_t tick)
{
    static const float amps[] = {0, 40, 85, 110, 95, 60, 20, -10, -10, 0,
                                 70, 105, 80, 30, 0, 50, 75, 75, 15, -10};
    return amps[(tick / 500u) % 20u];
}

static bool test_step_size(void)
{
    static const uint32_t step_ms[] = {10u, 100u, 500u};
    float heat[3];
    for(unsigned s = 0u; s < 3u; s++)
    {
        ams_fuse_heat_t m = {0};
        ams_fuse_heat_input_t in = reading(0u, 0.0f, 0.5f, 30.0f);
        ams_fuse_heat_update(&m, &cfg, &in);
        for(uint32_t t = step_ms[s]; t <= 1800000u; t += step_ms[s])
        {
            in = reading(t, lap_current(t - step_ms[s]), 0.5f, 30.0f);
            ams_fuse_heat_update(&m, &cfg, &in);
        }
        heat[s] = m.heat;
    }
    CHECK(same((double)heat[0], (double)heat[1], 0.001));
    CHECK(same((double)heat[1], (double)heat[2], 0.001));
    return true;
}

/* In normal driving the limits stay under the hard limits and move smoothly. */
static bool test_normal_driving(void)
{
    ams_fuse_heat_t m = {0};
    float last[AMS_SOP_HORIZONS] = {0.0f};
    float jump[AMS_SOP_HORIZONS] = {0.0f};
    for(uint32_t t = 0u; t < 1800000u; t += 100u)
    {
        const float cell_c = 25.0f + 20.0f * (float)t / 1800000.0f;
        const ams_fuse_heat_input_t in =
            reading(t, lap_current(t), 5.0f, cell_c);
        ams_fuse_heat_update(&m, &cfg, &in);
        for(unsigned h = 0u; h < AMS_SOP_HORIZONS; h++)
        {
            CHECK(m.discharge_limit_a[h] <= cfg.discharge_current_max_a[h]);
            CHECK(m.charge_limit_a[h] <= cfg.charge_current_max_a[h]);
            if(t > 0u)
                jump[h] = fmaxf(jump[h],
                                fabsf(m.discharge_limit_a[h] - last[h]));
            last[h] = m.discharge_limit_a[h];
        }
    }
    printf("  made-up 30 min drive: peak heat %.0f%%, lowest %.0f/%.0f/%.0f/%.0f A, "
           "biggest jump in one scan %.0f/%.0f/%.0f/%.0f A\n",
           (double)m.peak_heat * 100.0,
           (double)m.lowest_discharge_limit_a[0],
           (double)m.lowest_discharge_limit_a[1],
           (double)m.lowest_discharge_limit_a[2],
           (double)m.lowest_discharge_limit_a[3],
           (double)jump[0], (double)jump[1], (double)jump[2], (double)jump[3]);
    CHECK(jump[0] <= 10.0f && jump[1] <= 2.0f);
    CHECK(jump[2] <= 1.0f && jump[3] <= 1.0f);
    return true;
}

static uint32_t rng = 0x80A5EEDu;
static double random_between(double low, double high)
{
    rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
    return low + (high - low) * (double)rng / 4294967296.0;
}

/* Largest current that ends the window at 100% heat, found by searching. */
static double searched_limit(const double x[N], double d, double uncertainty,
                             double window_s, double hard)
{
    double sum = 0.0;
    for(unsigned i = 0u; i < N; i++) sum += x[i];
    const double heat = sum / rated_heat();
    double low = 0.0, high = 1000.0;
    for(unsigned k = 0u; k < 60u; k++)
    {
        const double middle = 0.5 * (low + high);
        if(heat_after(fitted, x, (middle + uncertainty) / d, window_s, NULL) <=
           rated_heat()) low = middle; else high = middle;
    }
    double least = 80.0 * d - uncertainty;
    if(heat > 1.5) least *= (2.0 - heat) / 0.5;
    if(heat >= 2.0) return 0.0;
    return fmin(hard, fmax(low, fmax(0.0, least)));
}

static bool test_against_reference(void)
{
    ams_fuse_heat_t m = {0};
    double x[N];
    uint32_t t = 0xFFFFF000u;       /* also crosses the tick wrap */
    ams_fuse_heat_input_t in = reading(t, 0.0f, 0.2f, 30.0f);
    ams_fuse_heat_update(&m, &cfg, &in);
    for(unsigned i = 0u; i < N; i++)
        x[i] = fitted[i].weight * pow(70.0 / derate(30.0), 2.0);
    unsigned faded = 0u, zero = 0u, bound = 0u;
    double amps = 0.0;
    for(uint32_t k = 0u; k < 200000u; k++)
    {
        const uint32_t dt = 5u + (uint32_t)random_between(0.0, 400.0);
        if(k % 50u == 0u)
            amps = random_between(-60.0, (k % 5000u < 1000u) ? 190.0 : 100.0);
        const double unc = random_between(0.0, 5.0);
        const double cell = random_between(-10.0, 90.0);
        t += dt;
        in = reading(t, (float)amps, (float)unc, (float)cell);
        ams_fuse_heat_update(&m, &cfg, &in);
        const double heat = heat_after(fitted, x,
            (fabs(amps) + unc) / derate(cell), (double)dt / 1000.0, x) /
            rated_heat();
        CHECK(same((double)m.heat, heat, 2.0e-4));
        faded += (heat > 1.5) && (heat < 2.0);
        zero += heat >= 2.0;
        for(unsigned h = 0u; h < AMS_SOP_HORIZONS; h++)
        {
            const double want = searched_limit(x, derate(cell), unc,
                (double)cfg.horizons_s[h],
                (double)cfg.discharge_current_max_a[h]);
            bound += want < (double)cfg.discharge_current_max_a[h];
            CHECK(same((double)m.discharge_limit_a[h], want, 0.1));
        }
    }
    CHECK(faded > 100u && zero > 100u && bound > 1000u);
    return true;
}

static bool test_power_on(void)
{
    ams_fuse_heat_t m = {0};
    ams_fuse_heat_input_t in = { .tick_ms = 50u };
    ams_fuse_heat_update(&m, &cfg, &in);
    CHECK(!m.started && !m.valid && (m.discharge_limit_a[0] == 0.0f));
    /* Fuse at 45 C: full limits straight away, heat of a steady 70 A. */
    in = reading(100u, 0.0f, 5.0f, 30.0f);
    ams_fuse_heat_update(&m, &cfg, &in);
    CHECK(m.started && m.valid);
    CHECK(same((double)m.heat, pow(70.0 / (80.0 * derate(30.0)), 2.0), 1e-4));
    for(unsigned h = 0u; h < AMS_SOP_HORIZONS; h++)
        CHECK(m.discharge_limit_a[h] == cfg.discharge_current_max_a[h]);
    return true;
}

static bool test_bad_readings_and_gaps(void)
{
    ams_fuse_heat_t m = {0}, good, bad;
    ams_fuse_heat_input_t in = reading(0u, 0.0f, 0.5f, 30.0f);
    ams_fuse_heat_update(&m, &cfg, &in);
    const float start = m.heat;

    /* A short dropout at 90 A counts as 90 A, and the limit is 0 A. */
    for(uint32_t t = 100u; t <= 20000u; t += 100u)
    {
        in = reading(t, 90.0f, 0.5f, 30.0f);
        ams_fuse_heat_update(&m, &cfg, &in);
    }
    good = m; bad = m;
    for(uint32_t t = 20100u; t <= 20900u; t += 100u)
    {
        in = reading(t, 90.0f, 0.5f, 30.0f);
        ams_fuse_heat_update(&good, &cfg, &in);
        in.rms_a = 0.0f;
        in.current_valid = false;
        ams_fuse_heat_update(&bad, &cfg, &in);
        CHECK(!bad.valid);
        for(unsigned h = 0u; h < AMS_SOP_HORIZONS; h++)
            CHECK(bad.discharge_limit_a[h] == 0.0f &&
                  bad.charge_limit_a[h] == 0.0f);
    }
    CHECK(same((double)bad.heat, (double)good.heat, 1.0e-6));
    CHECK(bad.restart_count == 0u);
    in = reading(21000u, 90.0f, 0.5f, 30.0f);
    ams_fuse_heat_update(&bad, &cfg, &in);
    CHECK(bad.valid && (bad.bad_ms == 0u) && (bad.discharge_limit_a[1] > 0.0f));

    /* NAN is a bad reading too, and must not get into the heat. */
    in = reading(21100u, NAN, 0.5f, 30.0f);
    ams_fuse_heat_update(&bad, &cfg, &in);
    CHECK(!bad.valid && isfinite(bad.heat));
    in = reading(21200u, 90.0f, 0.5f, NAN);
    ams_fuse_heat_update(&bad, &cfg, &in);
    CHECK(!bad.valid && isfinite(bad.heat));

    /* A cool fuse goes back to the start-up heat after a gap over 1 s. */
    for(uint32_t t = 21000u; t <= 400000u; t += 100u)
    {
        in = reading(t, 0.0f, 0.5f, 30.0f);
        ams_fuse_heat_update(&m, &cfg, &in);
    }
    CHECK(m.heat < 0.01f);
    good = m;
    in = reading(401000u, 0.0f, 0.5f, 30.0f);       /* exactly 1 s: no gap */
    ams_fuse_heat_update(&good, &cfg, &in);
    CHECK(good.heat < 0.01f && good.restart_count == 0u);
    bad = m;
    in = reading(401100u, 0.0f, 0.5f, 30.0f);
    ams_fuse_heat_update(&bad, &cfg, &in);
    CHECK(same((double)bad.heat, (double)start, 1.0e-4));
    CHECK(bad.restart_count == 1u && bad.valid);
    /* The same if updates keep coming without a good current. */
    for(uint32_t t = 400100u; t <= 402000u; t += 100u)
    {
        in = (ams_fuse_heat_input_t){ .tick_ms = t };
        ams_fuse_heat_update(&m, &cfg, &in);
    }
    CHECK(same((double)m.heat, (double)start, 1.0e-4));
    CHECK(m.restart_count == 1u);
    /* A reading that ended before the last missed one adds nothing twice. */
    good = m;
    in = reading(401950u, 0.0f, 0.5f, 30.0f);
    ams_fuse_heat_update(&m, &cfg, &in);
    CHECK(m.valid && m.tick_ms == 402000u && m.heat == good.heat);

    /* A hot fuse keeps its heat through a gap. */
    for(uint32_t t = 402100u; t <= 460000u; t += 100u)
    {
        in = reading(t, 110.0f, 0.5f, 30.0f);
        ams_fuse_heat_update(&m, &cfg, &in);
    }
    const float hot = m.heat;
    CHECK(hot > 1.3f);
    in = reading(490000u, 0.0f, 0.5f, 30.0f);
    ams_fuse_heat_update(&m, &cfg, &in);
    CHECK(m.heat >= hot);
    return true;
}

/* The driver holds the limit of one window for 20 minutes, or pulses it, with
 * 5 A more than measured. The real fuse may be 15% weaker and cool slowly. */
static bool test_fuse_survives(void)
{
    static const float cell_c[] = {10.0f, 30.0f, 45.0f};
    double worst[2] = {0.0, 0.0};
    for(unsigned c = 0u; c < 3u; c++)
        for(unsigned h = 0u; h < AMS_SOP_HORIZONS; h++)
            for(unsigned pulse_scans = 0u; pulse_scans <= 100u;
                pulse_scans = pulse_scans * 5u + 4u)
            {
                ams_fuse_heat_t m = {0};
                const double d = derate((double)cell_c[c]);
                double real[2][N];
                for(unsigned i = 0u; i < N; i++)
                {
                    real[0][i] = fitted[i].weight * pow(75.0 / d, 2.0);
                    real[1][i] = SLOW_FUSE[i].weight * pow(75.0 / d, 2.0);
                }
                ams_fuse_heat_input_t in = reading(0u, 0.0f, 5.0f, cell_c[c]);
                ams_fuse_heat_update(&m, &cfg, &in);
                for(uint32_t k = 1u; k <= 12000u; k++)
                {
                    const bool pull = (pulse_scans == 0u) ||
                                      ((k / pulse_scans) % 2u == 0u);
                    const float amps = pull ? m.discharge_limit_a[h] : 0.0f;
                    in = reading(k * 100u, amps, 5.0f, cell_c[c]);
                    ams_fuse_heat_update(&m, &cfg, &in);
                    worst[0] = fmax(worst[0], heat_after(fitted, real[0],
                        ((double)amps + 5.0) / d, 0.1, real[0]));
                    worst[1] = fmax(worst[1], heat_after(SLOW_FUSE, real[1],
                        ((double)amps + 5.0) / d, 0.1, real[1]));
                }
            }
    const double weak = 1.0 / (0.85 * 0.85);
    printf("  hottest real fuse: %.0f%% of melting as fitted, %.0f%% if it cools slowly, "
           "%.0f%% if also 15%% weaker\n", worst[0] * 100.0, worst[1] * 100.0,
           worst[1] * weak * 100.0);
    CHECK(worst[0] * weak < 1.0);
    CHECK(worst[1] * weak < 1.0);
    return true;
}

int main(void)
{
    static const struct { const char *name; bool (*run)(void); } tests[] = {
        {"melt curve within 2% in current", test_melt_curve},
        {"steady 70 A for 10 hours", test_steady_70a},
        {"same heat for 10, 100 and 500 ms steps", test_step_size},
        {"limits in normal driving", test_normal_driving},
        {"200k random updates against the reference", test_against_reference},
        {"power-on", test_power_on},
        {"bad readings and gaps", test_bad_readings_and_gaps},
        {"the fuse survives a driver at the limit", test_fuse_survives},
    };
    ams_sop_default_config(&cfg);
    for(unsigned i = 0u; i < N; i++)
    {
        fitted[i].tau = (double)ams_fuse_heat_stages()[i].tau_s;
        fitted[i].weight = (double)ams_fuse_heat_stages()[i].weight_per_a2;
    }
    for(unsigned i = 0u; i < sizeof(tests) / sizeof(tests[0]); i++)
    {
        if(!tests[i].run())
        {
            fprintf(stderr, "FAILED: %s\n", tests[i].name);
            return EXIT_FAILURE;
        }
        printf("PASS: %s\n", tests[i].name);
    }
    return EXIT_SUCCESS;
}
