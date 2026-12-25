/*
 * current_stream.h - pack current sampled 100,000 times a second in the background.
 * Author: Mahad Faisal* (2026)
 *
 * AMS_CURRENT_STREAM, off by default. TIM8 starts both converters together every
 * 10 us and DMA stores the pairs in a ring of 41 ms, so the CPU does nothing per
 * reading. Each start is moved by up to 2.8 us, or an inverter that switches at a
 * fraction of the sampling rate would look like a steady current. The grid itself
 * does not drift.
 *
 * Every 20 ms the current task takes from the ring:
 *   - the newest 2 ms, in place of the polled burst: this one goes to the trips,
 *   - one value for each of the last 62 x 0.32 ms, for the average and the RMS.
 * Of every 16 readings the highest and the lowest are dropped first.
 *
 * If the ring stops, the caller polls as before and starts it again. No fault.
 */
#ifndef CURRENT_STREAM_H
#define CURRENT_STREAM_H
#include <stdbool.h>
#include <stdint.h>

#include "config/ams_build_profile.h"

#define CURRENT_STREAM_PAIRS   4096u    /* a power of two */
#define CURRENT_STREAM_FAST    12u      /* groups of 16 in the newest 2 ms */
#define CURRENT_STREAM_BLOCKS  62u      /* of 32 readings, together 19.8 ms */

typedef struct
{
    float fast[2];                          /* counts; 0: ADC1, 1: ADC2 */
    float block[CURRENT_STREAM_BLOCKS][2];  /* counts, newest first */
    bool full;                              /* false: block[] is not filled yet */
} current_stream_t;

/* The arithmetic: `end` is the place after the newest pair. ADC1 is in the low half. */
void current_stream_reduce(const volatile uint32_t *ring, uint32_t end, current_stream_t *out);

#if AMS_CURRENT_STREAM
/* Channels of ADC1 and ADC2. The caller must not use these converters until the
 * stream is stopped. */
void current_stream_start(uint32_t adc1_channel, uint32_t adc2_channel);
bool current_stream_running(void);
/* Gives the converters back for polling, as they were. */
void current_stream_stop(void);
/* False: not running, too slow, overrun, or its setup changed. */
bool current_stream_read(current_stream_t *out);
/* The ring and the place after its newest pair. NULL: not running. */
const volatile uint32_t *current_stream_ring(uint32_t *end);
#endif
#endif
