/* The current around a fault, from the ring to the CAN frames. Author: Mahad Faisal* (2026)
 * With a file name it also writes the frames, 8 bytes each, and the readings they came from:
 * for a check of Tools/logs/fault_snapshot.py of the ECU. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "logic/current/fault_snapshot.h"

#define SIZE 4096u
#define DATA 14000u

static uint32_t ring[SIZE], end, ms;
static uint32_t all[400000], made;          /* every reading since the start */
static uint8_t data[DATA], head[8][8], log_[2100][8];
static unsigned frames, failures;
#define CHECK(x) do { if(!(x)) { printf("FAIL %d: %s\n", __LINE__, #x); failures++; } } while(0)

static const fault_snapshot_scale_t scale = {{2050.25f, 2040.5f}, 0.033573f};
static double hz, amplitude;
static bool noise;

static void sample(void)
{
    const double t = made / 100000.0;
    const double a = 2048.0 + amplitude * sin(2.0 * M_PI * hz * t);
    const uint32_t low = noise ? (uint32_t)rand() % 4096u : (uint32_t)lrint(a);
    const uint32_t high = noise ? (uint32_t)rand() % 4096u : 1000u;
    all[made++] = ring[end] = (high << 16u) | low;
    end = (end + 1u) % SIZE;
}

/* `cycles` of the current task; its start moves by up to 1 ms. The event is in the last. */
static void run(unsigned cycles, uint8_t why)
{
    for(unsigned c = 0u; c < cycles; c++)
    {
        const unsigned pairs = 1950u + (unsigned)rand() % 100u;
        for(unsigned i = 0u; i < pairs; i++) sample();
        ms += 20u;
        fault_snapshot_run(ring, SIZE, end, ms, (c == (cycles - 1u)) ? why : 0u, &scale);
    }
}

/* Reads all frames. The current task goes on, with a new event in between. */
static unsigned receive(void)
{
    uint8_t f[8], again[8];
    unsigned block = 0u, bytes = 0u;
    frames = 0u;
    while(fault_snapshot_frame(f))
    {
        CHECK(fault_snapshot_frame(again) && memcmp(f, again, 8u) == 0);
        fault_snapshot_sent();
        if(frames < 2100u) memcpy(log_[frames], f, 8u);
        CHECK(f[0] == (frames % 256u));
        if(f[0] == 0u)
        {
            block = frames / 256u;
            CHECK((f[1] >> 4u) == block);
            memcpy(head[block % 8u], f, 8u);
        }
        else
        {
            const unsigned at = (block * 255u + f[0] - 1u) * 7u;
            for(unsigned i = 0u; i < 7u && at + i < DATA; i++) { data[at + i] = f[1u + i]; bytes = at + i + 1u; }
        }
        frames++;
        if(frames == 100u) { noise = true; run(3u, FAULT_SNAPSHOT_LIMIT); noise = false; }
    }
    return bytes;
}

static unsigned wave(unsigned i, unsigned k) { return (unsigned)(data[6000u + i * 4u + k * 2u] << 8u) | data[6001u + i * 4u + k * 2u]; }

static double ripple(double f)      /* what is left of a ripple of 1000 counts */
{
    hz = f;
    amplitude = 1000.0;
    run(60u, FAULT_SNAPSHOT_OVERCURRENT);
    receive();
    unsigned low = 65535u, high = 0u;
    for(unsigned i = 0u; i < 2000u; i++) { const unsigned v = wave(i, 0u); if(v < low) low = v; if(v > high) high = v; CHECK(wave(i, 1u) == 16000u); }
    made = 0u;
    return (high - low) / 32000.0;
}

int main(int argc, char **argv)
{
    uint8_t f[8];
    CHECK(!fault_snapshot_frame(f));
    fault_snapshot_run(NULL, SIZE, 0u, 0u, FAULT_SNAPSHOT_BMS_OK, &scale);      /* no stream: only counted */
    CHECK(!fault_snapshot_frame(f));

    /* Every bit of the last 2000 pairs. */
    noise = true;
    run(70u, FAULT_SNAPSHOT_BMS_OK | FAULT_SNAPSHOT_LIMIT);
    noise = false;
    const uint32_t *const last = &all[made - 2000u];
    static uint32_t want[2000];
    memcpy(want, last, sizeof(want));
    CHECK(receive() == DATA && frames == 2008u);
    CHECK(frames * FAULT_SNAPSHOT_FRAME_MS >= 30000u);
    for(unsigned i = 0u; i < 2000u; i++)
    {
        const uint8_t *const d = &data[i * 3u];
        CHECK((((uint32_t)d[0] << 4u) | (d[1] >> 4u)) == (want[i] & 0xFFFu));
        CHECK((((uint32_t)(d[1] & 15u) << 8u) | d[2]) == (want[i] >> 16u));
    }
    CHECK(head[0][1] == 0x01u && head[0][2] == 3u && head[0][3] == 1u && head[0][4] == (2000u >> 8u) &&
          head[0][5] == (2000u & 255u) && head[0][6] < 50u && head[0][7] == 1u);
    CHECK(((head[1][2] << 8u) | head[1][3]) == 32804 && ((head[1][4] << 8u) | head[1][5]) == 32648);
    CHECK(((head[1][6] << 8u) | head[1][7]) == 33573);
    if(argc > 1)
    {
        FILE *const out = fopen(argv[1], "wb");
        if(out == NULL) return 1;
        fwrite(log_, 8u, frames, out);
        fwrite(want, 4u, 2000u, out);
        fclose(out);
    }

    /* The event while it was sending is only counted, and the second starts again after it. */
    amplitude = 0.0;
    run(6u, FAULT_SNAPSHOT_BMS_OK);
    const unsigned part = receive();
    CHECK(head[0][3] == 1u && (head[0][1] & 15u) == 2u);
    const unsigned got = (unsigned)(head[0][4] << 8u) | head[0][5];
    CHECK(got > 180u && got < 220u && part == ((6000u + got * 4u + 6u) / 7u) * 7u);
    for(unsigned i = 0u; i < got; i++) CHECK(wave(i, 0u) == 2048u * 16u && wave(i, 1u) == 16000u);

    /* Too late: the ring wrote over readings, so the second starts again. */
    run(60u, 0u);
    ms += 40u;
    run(2u, FAULT_SNAPSHOT_BMS_OK);
    receive();
    CHECK(((head[0][4] << 8u) | head[0][5]) < 50);

    /* The filter. */
    made = 0u;
    CHECK(fabs(ripple(100.0) - 1.0) < 0.01);
    CHECK(fabs(ripple(407.0) - 1.0) < 0.03);     /* never the same places on the wave */
    CHECK(fabs(ripple(790.0) - 0.5) < 0.1);
    CHECK(ripple(1310.0) < 0.003 && ripple(2010.0) < 0.003 && ripple(12010.0) < 0.003);

    /* When something happened: a step is in the wave where the lag says. */
    hz = 0.0; amplitude = 0.0;
    run(59u, 0u);
    const unsigned at = made;
    for(unsigned i = 0u; i < 1000u; i++) { ring[end] = (1000u << 16u) | 3048u; end = (end + 1u) % SIZE; made++; }
    ms += 10u;
    fault_snapshot_run(ring, SIZE, end, ms, FAULT_SNAPSHOT_BMS_OK, &scale);
    const unsigned now = made;
    receive();
    unsigned first = 0u;
    while(first < 1999u && wave(first, 0u) < 2548u * 16u) first++;
    const double place = now - head[0][6] - 200.5 - (1999.0 - first) * 50.0;
    CHECK(place >= at - 1.0 && place <= at + 50.0);

    if(failures != 0u) return 1;
    puts("PASS fault snapshot: every bit, one at a time, no stream, late, filter, time");
    return 0;
}
