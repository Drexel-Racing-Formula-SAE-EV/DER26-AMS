/* noise_spectrum.c - see noise_spectrum.h. Author: Mahad Faisal* (2026) */
#include "logic/current/noise_spectrum.h"

#include <math.h>
#include <stddef.h>

#include "arm_common_tables.h"
#include "arm_const_structs.h"
#include "dsp/transform_functions.h"

#define BINS          (NOISE_POINTS / 2u)
#define HZ_PER_BIN    (100000.0f / (float)NOISE_POINTS)
#define FIRST_BIN     2u        /* the window spreads the average over the first two */
#define BAND_1_BIN    21u       /* 1 kHz */
#define BAND_2_BIN    205u      /* 10 kHz */
#define NEAR_BINS     3u        /* a peak is this wide on both sides */
#define FLOOR_BINS    12u
#define MV_PER_COUNT  (3300.0f / 4095.0f / 0.6f)    /* at the sensor, before the divider */
#define COUNT_LOW     224u      /* 0.30 V and 4.70 V: the sensor is at its end */
#define COUNT_HIGH    3499u
#define PEAK_OVER_FLOOR 5.0f
#define REAL_FROM     10.0f
#define REAL_TO       25.0f
#define PICKUP_BELOW  4.0f

static const arm_rfft_fast_instance_f32 fft = {
    .Sint = { .fftLen = BINS, .pTwiddle = twiddleCoef_1024, .pBitRevTable = armBitRevIndexTable1024,
              .bitRevLength = ARMBITREVINDEXTABLE_1024_TABLE_LENGTH },
    .fftLenRFFT = NOISE_POINTS,
    .pTwiddleRFFT = twiddleCoef_rfft_2048 };

static uint32_t pairs[NOISE_POINTS];
static float in[NOISE_POINTS];
static float bin[NOISE_POINTS];
static float power[2][BINS];    /* amplitude squared in mV^2; 0: 800 A, 1: 50 A channel */

static bool channel_power(uint32_t channel)
{
    const uint32_t shift = 16u * channel;
    uint32_t sum = 0u;
    bool in_range = true;
    for(uint32_t i = 0u; i < NOISE_POINTS; i++)
    {
        const uint32_t count = (pairs[i] >> shift) & 0xFFFu;
        in_range = in_range && (count >= COUNT_LOW) && (count <= COUNT_HIGH);
        sum += count;
    }
    const float mean = (float)sum / (float)NOISE_POINTS;
    /* Hann window, turned on by one step per reading. */
    const float step_cos = cosf(6.28318531f / (float)NOISE_POINTS);
    const float step_sin = sinf(6.28318531f / (float)NOISE_POINTS);
    float cosine = 1.0f;
    float sine = 0.0f;
    for(uint32_t i = 0u; i < NOISE_POINTS; i++)
    {
        in[i] = ((float)((pairs[i] >> shift) & 0xFFFu) - mean) * (1.0f - cosine);
        const float next = (cosine * step_cos) - (sine * step_sin);
        sine = (sine * step_cos) + (cosine * step_sin);
        cosine = next;
    }
    arm_rfft_fast_f32(&fft, in, bin, 0u);
    const float scale = MV_PER_COUNT * 2.0f / (float)NOISE_POINTS; /* 1 - cos has a mean of 1 */
    power[channel][0] = 0.0f;
    for(uint32_t k = 1u; k < BINS; k++)
    {
        const float re = bin[2u * k] * scale;
        const float im = bin[(2u * k) + 1u] * scale;
        power[channel][k] = (re * re) + (im * im);
    }
    return in_range;
}

static float band_rms(uint32_t channel, uint32_t from, uint32_t to)
{
    float sum = 0.0f;
    for(uint32_t k = from; k < to; k++) sum += power[channel][k];
    /* Half the square of an amplitude; the window counts noise 1.5 times. */
    return sqrtf(sum * 0.5f / 1.5f);
}

/* The average amplitude around a peak, without the peak. */
static float floor_near(uint32_t channel, uint32_t k)
{
    float sum = 0.0f;
    uint32_t n = 0u;
    for(uint32_t d = NEAR_BINS + 1u; d <= FLOOR_BINS; d++)
    {
        if(k >= (FIRST_BIN + d)) { sum += power[channel][k - d]; n++; }
        if((k + d) < BINS) { sum += power[channel][k + d]; n++; }
    }
    return sqrtf(sum / (float)n);
}

void noise_spectrum_run(const volatile uint32_t *ring, uint32_t size, uint32_t end,
                        noise_spectrum_t *out)
{
    for(uint32_t i = 0u; i < NOISE_POINTS; i++)
    {
        pairs[i] = ring[(end - NOISE_POINTS + i) & (size - 1u)];
    }
    out->out_of_range_800a = !channel_power(0u);
    out->out_of_range_50a = !channel_power(1u);
    static const uint32_t edge[NOISE_BANDS + 1u] = {FIRST_BIN, BAND_1_BIN, BAND_2_BIN, BINS};
    for(uint32_t b = 0u; b < NOISE_BANDS; b++)
    {
        out->rms_mv_800a[b] = band_rms(0u, edge[b], edge[b + 1u]);
        out->rms_mv_50a[b] = band_rms(1u, edge[b], edge[b + 1u]);
    }

    /* The 50 A channel shows both kinds best, unless the current is too large for it. */
    const uint32_t c = out->out_of_range_50a ? 0u : 1u;
    uint32_t taken[NOISE_PEAKS];
    for(uint32_t p = 0u; p < NOISE_PEAKS; p++)
    {
        uint32_t best = 0u;
        for(uint32_t k = FIRST_BIN; k < (BINS - 1u); k++)
        {
            bool is_new = (power[c][k] >= power[c][k - 1u]) && (power[c][k] > power[c][k + 1u]) &&
                          ((best == 0u) || (power[c][k] > power[c][best]));
            for(uint32_t q = 0u; is_new && (q < p); q++)
            {
                is_new = (taken[q] == 0u) || (k > (taken[q] + NEAR_BINS)) || ((k + NEAR_BINS) < taken[q]);
            }
            if(is_new) best = k;
        }
        noise_peak_t *const peak = &out->peak[p];
        *peak = (noise_peak_t){ .hz = 0.0f };
        taken[p] = 0u;
        if((best == 0u) || !(sqrtf(power[c][best]) > (PEAK_OVER_FLOOR * floor_near(c, best)))) continue;
        taken[p] = best;
        /* Between two steps: with this window the two highest give the exact place. */
        const float middle = sqrtf(power[c][best]);
        const float left = sqrtf(power[c][best - 1u]);
        const float right = sqrtf(power[c][best + 1u]);
        const bool up = right > left;
        const float ratio = (up ? right : left) / middle;
        float off = ((2.0f * ratio) - 1.0f) / (ratio + 1.0f);
        off = (off < 0.0f) ? 0.0f : (off > 0.5f) ? 0.5f : off;
        const float arc = 3.14159265f * off;
        const float gain = (off < 0.001f) ? 1.0f : ((arc / sinf(arc)) * (1.0f - (off * off)));
        peak->hz = ((float)best + (up ? off : -off)) * HZ_PER_BIN;
        peak->mv_50a = sqrtf(power[1][best]) * gain;
        peak->mv_800a = sqrtf(power[0][best]) * gain;
        const bool clear = (sqrtf(power[0][best]) > (PEAK_OVER_FLOOR * floor_near(0u, best)));
        if(!out->out_of_range_50a && !out->out_of_range_800a && clear)
        {
            const float r = peak->mv_50a / peak->mv_800a;
            peak->verdict = ((r >= REAL_FROM) && (r <= REAL_TO)) ? NOISE_REAL :
                            (r < PICKUP_BELOW) ? NOISE_PICKUP : NOISE_UNKNOWN;
        }
    }
}

static uint16_t tenths(float mv)
{
    return (mv > 6553.0f) ? UINT16_MAX : (uint16_t)((mv * 10.0f) + 0.5f);
}

/* 0.01 mV is 1, and 40 more is ten times as much. 0: less. */
static uint8_t level(float mv)
{
    const float v = (mv > 0.01f) ? ((40.0f * log10f(mv * 100.0f)) + 1.5f) : 0.0f;
    return (v > 255.0f) ? UINT8_MAX : (uint8_t)v;
}

void noise_spectrum_encode(const noise_spectrum_t *s, uint8_t part, uint8_t sequence,
                           uint8_t stream_starts, uint8_t d[8])
{
    const uint32_t flags = (s->out_of_range_50a ? 1u : 0u) | (s->out_of_range_800a ? 2u : 0u);
    d[0] = (uint8_t)((uint32_t)(part & 3u) | ((uint32_t)sequence << 4u));
    if(part < NOISE_PEAKS)
    {
        const noise_peak_t *const p = &s->peak[part];
        const uint16_t hz = (uint16_t)(p->hz + 0.5f);
        const uint16_t a = tenths(p->mv_50a);
        const uint16_t b = tenths(p->mv_800a);
        d[1] = (uint8_t)(hz >> 8u);
        d[2] = (uint8_t)hz;
        d[3] = (uint8_t)(a >> 8u);
        d[4] = (uint8_t)a;
        d[5] = (uint8_t)(b >> 8u);
        d[6] = (uint8_t)b;
        d[7] = (uint8_t)((uint32_t)p->verdict | (flags << 4u));
        return;
    }
    for(uint32_t b = 0u; b < NOISE_BANDS; b++)
    {
        d[1u + b] = level(s->rms_mv_50a[b]);
        d[4u + b] = level(s->rms_mv_800a[b]);
    }
    d[7] = stream_starts;
}
