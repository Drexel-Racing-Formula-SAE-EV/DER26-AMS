/* current_stream.c - see current_stream.h. Author: Mahad Faisal* (2026) */
#include "drivers/current_stream.h"

#include <stddef.h>

#define GROUP 16u

/* Sum of 14 of 16 readings, for both converters: without the highest and lowest. */
static void group_sum(const volatile uint32_t *ring, uint32_t first, uint32_t sum[2])
{
    uint32_t total = 0u;    /* both halves at once: 16 x 4095 fits in 16 bits */
    uint32_t low1 = UINT32_MAX, high1 = 0u, low2 = UINT32_MAX, high2 = 0u;
    for(uint32_t i = 0u; i < GROUP; i++)
    {
        const uint32_t pair = ring[(first + i) & (CURRENT_STREAM_PAIRS - 1u)] & 0x0FFF0FFFu;
        const uint32_t one = pair & 0xFFFFu;
        total += pair;
        if(one < low1) low1 = one;
        if(one > high1) high1 = one;
        if(pair < low2) low2 = pair;    /* the upper half decides */
        if(pair > high2) high2 = pair;
    }
    sum[0] = (total & 0xFFFFu) - low1 - high1;
    sum[1] = (total >> 16u) - (low2 >> 16u) - (high2 >> 16u);
}

void current_stream_reduce(const volatile uint32_t *ring, uint32_t end, current_stream_t *out)
{
    uint32_t fast[2] = {0u, 0u};
    for(uint32_t b = 0u; b < CURRENT_STREAM_BLOCKS; b++)
    {
        uint32_t sum[2] = {0u, 0u};
        for(uint32_t g = 0u; g < 2u; g++)
        {
            uint32_t part[2];
            group_sum(ring, end - (((2u * b) + g + 1u) * GROUP), part);
            for(uint32_t k = 0u; k < 2u; k++)
            {
                sum[k] += part[k];
                if(((2u * b) + g) < CURRENT_STREAM_FAST) fast[k] += part[k];
            }
        }
        for(uint32_t k = 0u; k < 2u; k++)
        {
            out->block[b][k] = (float)sum[k] / (2.0f * (GROUP - 2.0f));
        }
    }
    for(uint32_t k = 0u; k < 2u; k++)
    {
        out->fast[k] = (float)fast[k] / (CURRENT_STREAM_FAST * (GROUP - 2.0f));
    }
}

#if AMS_CURRENT_STREAM
#include "main.h"

#define RATE_HZ       100000u
#define PAIRS_PER_MS  (RATE_HZ / 1000u)
#define SHIFT_NS      2800u     /* 10 us less 6.9 us for the conversion, and a margin */
#define SHIFTS        1021u     /* a prime: does not repeat in step with the ring */
#define SETTLE_LOOPS  1000u     /* more than the 3 us of the converters */
#define STOP_LOOPS    10000u
#define FAST_PAIRS    (CURRENT_STREAM_FAST * GROUP)
#define ALL_PAIRS     (CURRENT_STREAM_BLOCKS * 2u * GROUP)
#define PLACE_ERROR   300u      /* the 1 ms tick, twice, and a margin */
/* RM0410, DMA2: ADC1 is on stream 0 channel 0, TIM8_UP on stream 1 channel 7. SPI6
 * has streams 5 and 6. */
#define PAIR_DMA      DMA2_Stream0
#define SHIFT_DMA     DMA2_Stream1
#define DMA_CLEAR     (DMA_LIFCR_CTCIF0 | DMA_LIFCR_CHTIF0 | DMA_LIFCR_CTEIF0 | DMA_LIFCR_CDMEIF0 | \
                       DMA_LIFCR_CFEIF0 | DMA_LIFCR_CTCIF1 | DMA_LIFCR_CHTIF1 | DMA_LIFCR_CTEIF1 | \
                       DMA_LIFCR_CDMEIF1 | DMA_LIFCR_CFEIF1)
#define DMA_FAILED    (DMA_LISR_TEIF0 | DMA_LISR_DMEIF0 | DMA_LISR_TEIF1 | DMA_LISR_DMEIF1)
#define PAIR_MODE     (ADC_CCR_MULTI_2 | ADC_CCR_MULTI_1)   /* regular simultaneous */
#define PAIR_FIELDS   (ADC_CCR_MULTI | ADC_CCR_DMA | ADC_CCR_DDS)
#define SAMPLE_112    5u        /* cycles, of ADC_SAMPLETIME_112CYCLES */

/* The linker scripts keep this section in the first 128 KB of RAM, which is never
 * cached, and fail if it does not fit. */
static uint32_t ring[CURRENT_STREAM_PAIRS] __attribute__((section(".adc_ring"), aligned(4)));
static uint16_t shift[SHIFTS] __attribute__((section(".adc_ring"), aligned(4)));

static bool running;
static uint32_t old_cr2[2], old_ccr, last_place, last_ms, filled;
static uint32_t set_smpr[2][2], set_sqr3[2], set_cr2[2], set_ccr;

static void set_sample_time(ADC_TypeDef *adc, uint32_t channel)
{
    if(channel > 9u)
    {
        const uint32_t at = 3u * (channel - 10u);
        adc->SMPR1 = (adc->SMPR1 & ~(7uL << at)) | (SAMPLE_112 << at);
    }
    else
    {
        const uint32_t at = 3u * channel;
        adc->SMPR2 = (adc->SMPR2 & ~(7uL << at)) | (SAMPLE_112 << at);
    }
}

static void dma_off(DMA_Stream_TypeDef *stream)
{
    stream->CR &= ~DMA_SxCR_EN;
    for(uint32_t left = STOP_LOOPS; ((stream->CR & DMA_SxCR_EN) != 0u) && (left != 0u); left--) { }
}

void current_stream_stop(void)
{
    if(!running) return;
    running = false;
    TIM8->CR1 = 0u;
    TIM8->DIER = 0u;
    dma_off(PAIR_DMA);
    dma_off(SHIFT_DMA);
    ADC1->CR2 = old_cr2[0] & ~ADC_CR2_ADON;
    ADC2->CR2 = old_cr2[1] & ~ADC_CR2_ADON;
    ADC123_COMMON->CCR = (ADC123_COMMON->CCR & ~PAIR_FIELDS) | (old_ccr & PAIR_FIELDS);
    ADC1->SR = 0u;
    ADC2->SR = 0u;
}

static uint32_t place(void)
{
    return (CURRENT_STREAM_PAIRS - PAIR_DMA->NDTR) & (CURRENT_STREAM_PAIRS - 1u);
}

bool current_stream_running(void) { return running; }

void current_stream_start(uint32_t adc1_channel, uint32_t adc2_channel)
{
    ADC_TypeDef *const adc[2] = {ADC1, ADC2};
    const uint32_t channel[2] = {adc1_channel, adc2_channel};
    current_stream_stop();
    __HAL_RCC_DMA2_CLK_ENABLE();
    __HAL_RCC_TIM8_CLK_ENABLE();
    /* The timers of APB2 run at twice its clock. */
    const uint32_t timer_hz = 2u * HAL_RCC_GetPCLK2Freq();
    const uint32_t most = (uint32_t)(((uint64_t)timer_hz * SHIFT_NS) / 1000000000u);
    uint32_t random = 0xACE1u;
    for(uint32_t i = 0u; i < SHIFTS; i++)
    {
        random = (random * 1664525u) + 1013904223u;
        shift[i] = (uint16_t)(1u + (((random >> 16u) * most) >> 16u));
    }

    TIM8->CR1 = 0u;
    dma_off(PAIR_DMA);
    dma_off(SHIFT_DMA);
    DMA2->LIFCR = DMA_CLEAR;
    PAIR_DMA->PAR = (uint32_t)(uintptr_t)&ADC123_COMMON->CDR;
    PAIR_DMA->M0AR = (uint32_t)(uintptr_t)ring;
    PAIR_DMA->NDTR = CURRENT_STREAM_PAIRS;
    PAIR_DMA->FCR = 0u;
    PAIR_DMA->CR = DMA_SxCR_PL | DMA_SxCR_MSIZE_1 | DMA_SxCR_PSIZE_1 | DMA_SxCR_MINC | DMA_SxCR_CIRC;
    SHIFT_DMA->PAR = (uint32_t)(uintptr_t)&TIM8->CCR1;
    SHIFT_DMA->M0AR = (uint32_t)(uintptr_t)shift;
    SHIFT_DMA->NDTR = SHIFTS;
    SHIFT_DMA->FCR = 0u;
    SHIFT_DMA->CR = (7uL << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_PL | DMA_SxCR_MSIZE_0 | DMA_SxCR_PSIZE_0 |
                    DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_DIR_0;

    old_ccr = ADC123_COMMON->CCR;
    for(uint32_t k = 0u; k < 2u; k++)
    {
        old_cr2[k] = adc[k]->CR2;
        /* Right aligned. TIM8 starts the first converter, that one starts the second. */
        adc[k]->CR2 = (k == 0u) ? (ADC_EXTERNALTRIGCONV_T8_TRGO | ADC_EXTERNALTRIGCONVEDGE_RISING) : 0u;
        adc[k]->SQR1 &= ~ADC_SQR1_L;
        adc[k]->SQR3 = channel[k];
        set_sample_time(adc[k], channel[k]);
        adc[k]->SR = 0u;
    }
    ADC123_COMMON->CCR = (old_ccr & ~PAIR_FIELDS) | PAIR_MODE | ADC_CCR_DMA_1 | ADC_CCR_DDS;
    for(uint32_t k = 0u; k < 2u; k++)
    {
        adc[k]->CR2 |= ADC_CR2_ADON;
        set_cr2[k] = adc[k]->CR2;
        set_sqr3[k] = adc[k]->SQR3;
        set_smpr[k][0] = adc[k]->SMPR1;
        set_smpr[k][1] = adc[k]->SMPR2;
    }
    set_ccr = ADC123_COMMON->CCR;
    for(volatile uint32_t i = 0u; i < SETTLE_LOOPS; i++) { }

    PAIR_DMA->CR |= DMA_SxCR_EN;
    SHIFT_DMA->CR |= DMA_SxCR_EN;
    /* The compare output rises once in every period, at CCR1: that edge is the start.
     * CCR1 is written one period ahead. */
    TIM8->PSC = 0u;
    TIM8->ARR = (timer_hz / RATE_HZ) - 1u;
    TIM8->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_0 | TIM_CCMR1_OC1PE;
    TIM8->CCR1 = 1u;
    TIM8->CR2 = TIM_CR2_MMS_2;      /* OC1REF -> TRGO */
    TIM8->CNT = 0u;
    TIM8->EGR = TIM_EGR_UG;
    TIM8->SR = 0u;
    TIM8->DIER = TIM_DIER_UDE;
    last_place = place();
    last_ms = HAL_GetTick();
    filled = 0u;
    running = true;
    TIM8->CR1 = TIM_CR1_CEN;
}

/* What noise on the supply could change; a restart writes it all again. */
static bool setup_ok(void)
{
    ADC_TypeDef *const adc[2] = {ADC1, ADC2};
    for(uint32_t k = 0u; k < 2u; k++)
    {
        if((adc[k]->CR2 != set_cr2[k]) || (adc[k]->SQR3 != set_sqr3[k]) ||
           (adc[k]->SMPR1 != set_smpr[k][0]) || (adc[k]->SMPR2 != set_smpr[k][1]) ||
           ((adc[k]->SR & ADC_SR_OVR) != 0u))
        {
            return false;
        }
    }
    return (ADC123_COMMON->CCR == set_ccr) && ((DMA2->LISR & DMA_FAILED) == 0u) &&
           ((PAIR_DMA->CR & DMA_SxCR_EN) != 0u) && ((SHIFT_DMA->CR & DMA_SxCR_EN) != 0u) &&
           ((TIM8->CR1 & TIM_CR1_CEN) != 0u);
}

bool current_stream_read(current_stream_t *out)
{
    if(!running || !setup_ok()) return false;
    const uint32_t end = place();
    const uint32_t now = HAL_GetTick();
    const uint32_t expected = (now - last_ms) * PAIRS_PER_MS;
    const uint32_t moved = (end - last_place) & (CURRENT_STREAM_PAIRS - 1u);
    /* The ring must have moved as far as the time says, whole turns aside. */
    const uint32_t off = (moved - expected + PLACE_ERROR) & (CURRENT_STREAM_PAIRS - 1u);
    if(off > (2u * PLACE_ERROR)) return false;
    last_place = end;
    last_ms = now;
    filled += (expected < CURRENT_STREAM_PAIRS) ? moved : CURRENT_STREAM_PAIRS;
    if(filled > CURRENT_STREAM_PAIRS) filled = CURRENT_STREAM_PAIRS;
    if(filled < FAST_PAIRS) return false;
    current_stream_reduce(ring, end, out);
    out->full = filled >= ALL_PAIRS;
    /* Held up so long that the ring wrote over what was being read? */
    return (uint32_t)(HAL_GetTick() - now) < ((CURRENT_STREAM_PAIRS - ALL_PAIRS) / PAIRS_PER_MS);
}

const volatile uint32_t *current_stream_ring(uint32_t *end)
{
    if(!running || (filled < CURRENT_STREAM_PAIRS)) return NULL;
    *end = place();
    return ring;
}
#endif
