/* The arithmetic of the current sample stream. Author: Mahad Faisal* (2026) */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "drivers/current_stream.h"

static uint32_t ring[CURRENT_STREAM_PAIRS];
static unsigned failures;
#define CHECK(x) do { if(!(x)) { printf("FAIL %d: %s\n", __LINE__, #x); failures++; } } while(0)

static void fill(uint32_t one, uint32_t two)
{
    for(uint32_t i = 0u; i < CURRENT_STREAM_PAIRS; i++) ring[i] = (two << 16u) | one;
}

int main(void)
{
    static current_stream_t s;
    const uint32_t ends[] = {0u, 5u, 100u, 2047u, 4095u};
    for(unsigned e = 0u; e < 5u; e++)
    {
        const uint32_t end = ends[e];
        /* Both halves on their own, at any place in the ring. */
        fill(2047u, 4095u);
        current_stream_reduce(ring, end, &s);
        CHECK(s.fast[0] == 2047.0f && s.fast[1] == 4095.0f);
        CHECK(s.block[0][0] == 2047.0f && s.block[CURRENT_STREAM_BLOCKS - 1u][1] == 4095.0f);
        fill(4095u, 0u);
        current_stream_reduce(ring, end, &s);
        CHECK(s.fast[0] == 4095.0f && s.fast[1] == 0.0f);

        /* One spike up and one down in every 16 readings change nothing. */
        fill(2000u, 1000u);
        for(uint32_t i = 0u; i < 1984u; i += 16u)
        {
            ring[(end - 1984u + i + 3u) & 4095u] = (4095u << 16u) | 0u;
            ring[(end - 1984u + i + 11u) & 4095u] = (0u << 16u) | 4095u;
        }
        current_stream_reduce(ring, end, &s);
        CHECK(s.fast[0] == 2000.0f && s.fast[1] == 1000.0f);
        CHECK(s.block[30][0] == 2000.0f && s.block[61][1] == 1000.0f);

        /* A step 2 ms ago is fully in the fast value, and in 6 of the 62 blocks. */
        fill(1000u, 1000u);
        for(uint32_t i = 1u; i <= 192u; i++) ring[(end - i) & 4095u] = (3000u << 16u) | 3000u;
        current_stream_reduce(ring, end, &s);
        CHECK(s.fast[0] == 3000.0f && s.fast[1] == 3000.0f);
        CHECK(s.block[5][0] == 3000.0f && s.block[6][0] == 1000.0f);
        CHECK(sizeof(ring) == 16384u);
    }
    if(failures != 0u) { printf("%u failures\n", failures); return 1; }
    puts("PASS current sample stream: spikes, step, both converters, every place in the ring");
    return 0;
}
