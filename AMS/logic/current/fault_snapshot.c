/* fault_snapshot.c - see fault_snapshot.h. Author: Mahad Faisal* (2026) */
#include "logic/current/fault_snapshot.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define HALF        (FAULT_SNAPSHOT_TAPS / 2u)
#define CUTOFF      (800.0f / 100000.0f)    /* of the sample rate */
#define ONE         32768                   /* the sum of all steps */
#define TO_16TH     11u                     /* counts x ONE -> 1/16 count */
#define LATE_MS     30u                     /* the ring is 41 ms long */
#define RAW_BYTES   (FAULT_SNAPSHOT_RAW * 3u)
#define PER_FRAME   7u
#define PER_BLOCK   (255u * PER_FRAME)      /* a header and 255 frames */
#define VERSION     1u
_Static_assert((((RAW_BYTES + (FAULT_SNAPSHOT_WAVE * 4u)) / PER_BLOCK) + 1u) <= 16u, "4 bits for the block");

/* The current task owns all of it until it sets `sending`, then the CAN task until it
 * clears it. */
static uint8_t raw[RAW_BYTES];
static uint16_t wave[FAULT_SNAPSHOT_WAVE][2];
static uint32_t wave_next, wave_used;
static bool sending;
static uint32_t frame;                      /* 0 to 255: a block's header and its data */
static uint32_t block;
static uint8_t number, reasons, lag, missed_before;
static uint16_t zero_16th[2], scale_ua;

/* Current task. */
static uint8_t missed;             /* events while sending or without the stream */
static int16_t step[HALF];                  /* the other half is the same, mirrored */
static uint32_t taken, last_ms;
static bool started;

static bool is_sending(void) { return __atomic_load_n(&sending, __ATOMIC_ACQUIRE); }

static void make_filter(void)
{
    const float pi = 3.14159265f;
    float h[HALF], sum = 0.0f;
    for(uint32_t i = 0u; i < HALF; i++)
    {
        const float x = (float)i - ((float)FAULT_SNAPSHOT_TAPS - 1.0f) / 2.0f;
        const float window = 0.54f - (0.46f * cosf((2.0f * pi * (float)i) / ((float)FAULT_SNAPSHOT_TAPS - 1.0f)));
        h[i] = window * sinf(2.0f * pi * CUTOFF * x) / (pi * x);
        sum += 2.0f * h[i];
    }
    int32_t left = ONE / 2;
    for(uint32_t i = 0u; i < HALF; i++)
    {
        step[i] = (int16_t)lrintf((h[i] * (float)ONE) / sum);
        left -= step[i];
    }
    /* A steady current must come out exactly: what rounding left over goes to the middle. */
    for(uint32_t i = HALF - 1u; left != 0; i--)
    {
        const int32_t one = (left > 0) ? 1 : -1;
        step[i] = (int16_t)(step[i] + one);
        left -= one;
    }
}

/* The FAULT_SNAPSHOT_TAPS pairs before `end`. */
static void filter(const volatile uint32_t *ring, uint32_t mask, uint32_t end, uint16_t out[2])
{
    int32_t sum[2] = {0, 0};
    for(uint32_t i = 0u; i < HALF; i++)
    {
        /* Both halves at once: 2 x 4095 fits in 16 bits. */
        const uint32_t two = (ring[(end - FAULT_SNAPSHOT_TAPS + i) & mask] & 0x0FFF0FFFu) +
                             (ring[(end - 1u - i) & mask] & 0x0FFF0FFFu);
        sum[0] += (int32_t)(two & 0xFFFFu) * step[i];
        sum[1] += (int32_t)(two >> 16u) * step[i];
    }
    for(uint32_t k = 0u; k < 2u; k++)
    {
        const int32_t v = (sum[k] + (1 << (TO_16TH - 1u))) >> TO_16TH;
        out[k] = (uint16_t)((v < 0) ? 0 : ((v > UINT16_MAX) ? UINT16_MAX : v));
    }
}

static uint16_t to_u16(float v)
{
    return !(v > 0.0f) ? 0u : ((v >= 65535.0f) ? UINT16_MAX : (uint16_t)lrintf(v));
}

static void take(const volatile uint32_t *ring, uint32_t mask, uint32_t end, uint8_t why,
                 const fault_snapshot_scale_t *scale)
{
    uint8_t *to = raw;
    for(uint32_t i = 0u; i < FAULT_SNAPSHOT_RAW; i++)
    {
        const uint32_t pair = ring[(end - FAULT_SNAPSHOT_RAW + i) & mask];
        const uint32_t low = pair & 0xFFFu, high = (pair >> 16u) & 0xFFFu;
        *to++ = (uint8_t)(low >> 4u);
        *to++ = (uint8_t)((low << 4u) | (high >> 8u));
        *to++ = (uint8_t)high;
    }
    reasons = why;
    lag = (uint8_t)((end - taken) & mask);  /* less than FAULT_SNAPSHOT_THIN */
    missed_before = missed;
    missed = 0u;
    zero_16th[0] = to_u16(scale->zero[0] * 16.0f);
    zero_16th[1] = to_u16(scale->zero[1] * 16.0f);
    scale_ua = to_u16(scale->a_per_count_50a * 1.0e6f);
    number = (uint8_t)((number + 1u) & 15u);
    frame = 0u;
    block = 0u;
    started = false;                        /* the next second begins after the sending */
    __atomic_store_n(&sending, true, __ATOMIC_RELEASE);
}

void fault_snapshot_run(const volatile uint32_t *ring, uint32_t size, uint32_t end, uint32_t now_ms,
                        uint8_t why, const fault_snapshot_scale_t *scale)
{
    const bool busy = is_sending();
    if(busy || (ring == NULL))
    {
        if((why != 0u) && (missed != UINT8_MAX)) missed++;
        if(!busy) started = false;
        return;
    }
    const uint32_t mask = size - 1u;
    if(!started || ((uint32_t)(now_ms - last_ms) > LATE_MS))
    {
        if(step[HALF - 1u] == 0) make_filter();
        started = true;
        taken = end;
        wave_next = 0u;
        wave_used = 0u;
    }
    last_ms = now_ms;
    while(((end - taken) & mask) >= FAULT_SNAPSHOT_THIN)
    {
        taken = (taken + FAULT_SNAPSHOT_THIN) & mask;
        filter(ring, mask, taken, wave[wave_next]);
        wave_next = (wave_next + 1u) % FAULT_SNAPSHOT_WAVE;
        if(wave_used < FAULT_SNAPSHOT_WAVE) wave_used++;
    }
    if(why != 0u) take(ring, mask, end, why, scale);
}

static uint8_t data_byte(uint32_t i)
{
    if(i < RAW_BYTES) return raw[i];
    i -= RAW_BYTES;
    const uint32_t pair = (wave_next + FAULT_SNAPSHOT_WAVE - wave_used + (i / 4u)) % FAULT_SNAPSHOT_WAVE;
    const uint16_t v = wave[pair][(i / 2u) % 2u];
    return (uint8_t)(((i % 2u) == 0u) ? (v >> 8u) : v);
}

static uint32_t data_bytes(void) { return RAW_BYTES + (wave_used * 4u); }

static void put_u16(uint8_t *to, uint16_t v)
{
    to[0] = (uint8_t)(v >> 8u);
    to[1] = (uint8_t)v;
}

bool fault_snapshot_frame(uint8_t payload[8])
{
    if(!is_sending()) return false;
    memset(payload, 0, 8u);
    payload[0] = (uint8_t)frame;
    if(frame == 0u)
    {
        payload[1] = (uint8_t)((block << 4u) | number);
        if((block % 2u) == 0u)
        {
            payload[2] = reasons;
            payload[3] = missed_before;
            put_u16(&payload[4], (uint16_t)wave_used);
            payload[6] = lag;
            payload[7] = VERSION;
        }
        else
        {
            put_u16(&payload[2], zero_16th[0]);
            put_u16(&payload[4], zero_16th[1]);
            put_u16(&payload[6], scale_ua);
        }
        return true;
    }
    const uint32_t at = (block * PER_BLOCK) + ((frame - 1u) * PER_FRAME);
    for(uint32_t i = 0u; (i < PER_FRAME) && ((at + i) < data_bytes()); i++) payload[1u + i] = data_byte(at + i);
    return true;
}

void fault_snapshot_sent(void)
{
    if(!is_sending()) return;
    if(((block * PER_BLOCK) + (frame * PER_FRAME)) >= data_bytes())
    {
        __atomic_store_n(&sending, false, __ATOMIC_RELEASE);
        return;
    }
    frame++;
    if(frame > 255u)
    {
        frame = 0u;
        block++;
    }
}
