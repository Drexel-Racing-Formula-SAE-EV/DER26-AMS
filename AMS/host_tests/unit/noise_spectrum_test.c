/* Known signals through the noise spectrum. Author: Mahad Faisal* (2026) */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "logic/current/noise_spectrum.h"

#define PAIRS 4096u
static uint32_t ring[PAIRS];
static unsigned failures;
#define CHECK(x) do { if(!(x)) { printf("FAIL %d: %s\n", __LINE__, #x); failures++; } } while(0)

typedef struct { double hz, mv_50a, mv_800a; } tone_t;

static double rnd(void) { return (2.0 * rand() / RAND_MAX) - 1.0; }

static unsigned end;    /* the newest pair is in front of it */

/* Counts of both channels, as the ring has them. The starts are moved by 0 to 2.8 us. */
static void fill(const tone_t *tone, unsigned tones, double dc_a, double noise_mv)
{
    end = (unsigned)rand() % PAIRS;
    for(unsigned i = 0; i < PAIRS; i++)
    {
        const double t = (i * 10e-6) + (1.4e-6 * (1.0 + rnd()));
        double mv[2] = {2500.0 + (dc_a * 2.5), 2500.0 + (dc_a * 40.0)};
        for(unsigned k = 0; k < tones; k++)
        {
            const double s = sin((6.283185307179586 * tone[k].hz * t) + k);
            mv[0] += tone[k].mv_800a * s;
            mv[1] += tone[k].mv_50a * s;
        }
        uint32_t c[2];
        for(unsigned k = 0; k < 2; k++)
        {
            const double v = fmin(fmax(mv[k], 280.0), 4720.0) + (noise_mv * rnd());
            c[k] = (uint32_t)lrint(v * 0.6 * 4095.0 / 3300.0);
        }
        ring[(end + i) % PAIRS] = (c[1] << 16) | c[0];
    }
}

static const noise_peak_t *find(const noise_spectrum_t *s, double hz)
{
    for(unsigned i = 0; i < NOISE_PEAKS; i++) if(fabs(s->peak[i].hz - hz) < 10.0) return &s->peak[i];
    return NULL;
}

int main(void)
{
    static noise_spectrum_t s;
    srand(1);
    /* One at a time: real current, and the same voltage on both channels. */
    for(double hz = 100.0; hz < 49000.0; hz *= 1.071)
    {
        const tone_t real = {hz, 200.0, 12.5}, pickup = {hz, 20.0, 20.0};
        fill(&real, 1, 10.0, 1.0);
        noise_spectrum_run(ring, PAIRS, end, &s);
        const noise_peak_t *p = find(&s, hz);
        CHECK(p == &s.peak[0]);
        if(p) CHECK(fabs(p->mv_50a / 200.0 - 1.0) < 0.15 && fabs(p->mv_800a / 12.5 - 1.0) < 0.15);
        if(p) CHECK(p->verdict == NOISE_REAL);
        fill(&pickup, 1, 10.0, 1.0);
        noise_spectrum_run(ring, PAIRS, end, &s);
        p = find(&s, hz);
        CHECK(p == &s.peak[0]);
        if(p) CHECK(fabs(p->mv_50a / 20.0 - 1.0) < 0.15 && p->verdict == NOISE_PICKUP);
    }
    puts("PASS single tones: within 10 Hz and 15 %, verdict right");

    /* All at once: motor ripple, stall mode and the inverter. */
    for(double hz = 12000.0; hz < 17000.0; hz += 313.0)
    {
        const tone_t mix[] = {{215.0, 160.0, 10.0}, {2000.0, 30.0, 25.0}, {hz, 60.0, 60.0}, {835.0, 100.0, 6.25}};
        fill(mix, 3, -20.0, 5.0);
        noise_spectrum_run(ring, PAIRS, end, &s);
        const noise_peak_t *a = find(&s, 215.0), *b = find(&s, 2000.0), *c = find(&s, hz);
        CHECK(a && b && c);
        if(a && b && c) CHECK(a->verdict == NOISE_REAL && b->verdict == NOISE_PICKUP && c->verdict == NOISE_PICKUP);
        if(c) CHECK(fabs(c->mv_800a / 60.0 - 1.0) < 0.15);
        CHECK(fabs(s.rms_mv_800a[2] / 42.5 - 1.0) < 0.1 && fabs(s.rms_mv_50a[0] / 113.1 - 1.0) < 0.1);
        fill(&mix[3], 1, 0.0, 5.0);
        noise_spectrum_run(ring, PAIRS, end, &s);
        a = find(&s, 835.0);
        CHECK(a && a->verdict == NOISE_REAL && s.peak[1].hz == 0.0f);
    }
    puts("PASS three tones at once, bands, and no peak where there is none");

    /* Noise alone has no peak. 70 A: the 50 A channel is at its end, so no verdict. */
    fill(NULL, 0, 5.0, 20.0);
    noise_spectrum_run(ring, PAIRS, end, &s);
    CHECK(s.peak[0].hz == 0.0f || s.peak[0].mv_50a < 3.0f);
    CHECK(fabs(s.rms_mv_50a[2] / (20.0 / sqrt(3.0) * sqrt(0.8)) - 1.0) < 0.1);
    const tone_t large = {1000.0, 200.0, 12.5};
    fill(&large, 1, 70.0, 1.0);
    noise_spectrum_run(ring, PAIRS, end, &s);
    const noise_peak_t *p = find(&s, 1000.0);
    CHECK(s.out_of_range_50a && !s.out_of_range_800a && p && p->verdict == NOISE_UNKNOWN);
    CHECK(p && fabs(p->mv_800a / 12.5 - 1.0) < 0.15);
    /* Nothing at all. */
    for(unsigned i = 0; i < PAIRS; i++) ring[i] = (2000u << 16) | 1861u;
    noise_spectrum_run(ring, PAIRS, end, &s);
    CHECK(s.peak[0].hz == 0.0f && s.rms_mv_50a[0] < 0.01f);
    puts("PASS noise, a channel at its end, silence");

    uint8_t d[8];
    s.peak[1] = (noise_peak_t){14210.4f, 6.04f, 5.96f, NOISE_PICKUP};
    s.rms_mv_50a[1] = 1.0f; s.rms_mv_800a[2] = 100.0f; s.out_of_range_50a = true;
    noise_spectrum_encode(&s, 1u, 5u, 1u, d);
    CHECK(d[0] == 0x51 && ((d[1] << 8) | d[2]) == 14210 && d[4] == 60 && d[6] == 60 && d[7] == 0x12);
    noise_spectrum_encode(&s, 3u, 5u, 9u, d);
    CHECK(d[0] == 0x53 && d[2] == 81 && d[6] == 161 && d[1] == 0 && d[7] == 9);
    if(failures != 0u) { printf("%u failures\n", failures); return 1; }
    puts("PASS noise spectrum");
    return 0;
}
