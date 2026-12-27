/*
 * noise_spectrum.h - what noise and ripple the pack current signal holds, once a
 * second, for the log only. Author: Mahad Faisal* (2026)
 *
 * 2048 pairs of the sample stream (drivers/current_stream.h), 20 ms: 49 Hz steps up
 * to 50 kHz. Real current gives 16 times more voltage on the 50 A channel than on the
 * 800 A channel. Noise picked up behind the sensor gives about the same on both.
 */
#ifndef NOISE_SPECTRUM_H
#define NOISE_SPECTRUM_H
#include <stdbool.h>
#include <stdint.h>

#include "config/ams_build_profile.h"

#define NOISE_POINTS 2048u
#define NOISE_PEAKS  3u
#define NOISE_BANDS  3u     /* 100 Hz to 1 kHz, to 10 kHz, to 50 kHz */
#define NOISE_FRAMES (NOISE_PEAKS + 1u)

typedef enum
{
    NOISE_UNKNOWN = 0,      /* too small, or a channel at its end */
    NOISE_REAL,
    NOISE_PICKUP,
} noise_verdict_t;

typedef struct
{
    float hz;               /* 0: no further peak */
    float mv_50a;           /* amplitude at the sensor; the ADC pin has 0.6 of it */
    float mv_800a;
    noise_verdict_t verdict;
} noise_peak_t;

typedef struct
{
    noise_peak_t peak[NOISE_PEAKS];         /* largest first */
    float rms_mv_50a[NOISE_BANDS];
    float rms_mv_800a[NOISE_BANDS];
    bool out_of_range_50a;
    bool out_of_range_800a;
} noise_spectrum_t;

/* `ring` has `size` pairs, a power of two; `end` is the place after the newest. The
 * 800 A channel is in the low half. About 2 ms. One caller: it has static buffers. */
void noise_spectrum_run(const volatile uint32_t *ring, uint32_t size, uint32_t end,
                        noise_spectrum_t *out);

/* 0x6C7, one frame per part. docs/ams/AMS_ECU_CAN_CONTRACT.md */
void noise_spectrum_encode(const noise_spectrum_t *s, uint8_t part, uint8_t sequence,
                           uint8_t stream_starts, uint8_t payload[8]);
#endif
