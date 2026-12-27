/* chip_supply.c - see chip_supply.h. IDENTICAL COPY in DER26-AMS and DER26-ECU.
 * Author: Mahad Faisal* (2026) */
#include "shared/diag/chip_supply.h"

#include <stddef.h>

#define CAL_MV 3300

bool chip_supply_convert(uint32_t vref_sum, uint32_t temp_sum, uint16_t vref_cal,
                         uint16_t temp_30c, uint16_t temp_110c, chip_supply_t *out)
{
    if((vref_sum == 0u) || (vref_cal == 0u) || (vref_cal == UINT16_MAX) ||
       (temp_110c <= temp_30c))
    {
        return false;
    }
    const int32_t mv = (int32_t)(((uint32_t)CAL_MV * vref_cal * CHIP_SUPPLY_READINGS +
                                  (vref_sum / 2u)) / vref_sum);
    /* The temperature sensor was calibrated at 3.3 V. */
    const int32_t raw10 = (int32_t)(((int64_t)temp_sum * 10 * mv) /
                                    (CAL_MV * (int32_t)CHIP_SUPPLY_READINGS));
    const int32_t deci = 300 + (((raw10 - ((int32_t)temp_30c * 10)) * 80) /
                                ((int32_t)temp_110c - (int32_t)temp_30c));
    if((mv < 1500) || (mv > 4000) || (deci < -600) || (deci > 2000))
    {
        return false;
    }
    out->supply_mv = (uint16_t)mv;
    out->temp_deci_c = (int16_t)deci;
    return true;
}

/* A power-up sets the brown-out flag too, and every reset the pin flag. */
chip_reset_t chip_reset_reason(uint8_t csr_top)
{
    if((csr_top & 0x08u) != 0u) return CHIP_RESET_POWER_UP;
    if((csr_top & 0x02u) != 0u) return CHIP_RESET_BROWN_OUT;
    if((csr_top & 0x60u) != 0u) return CHIP_RESET_WATCHDOG;
    if((csr_top & 0x10u) != 0u) return CHIP_RESET_SOFTWARE;
    if((csr_top & 0x04u) != 0u) return CHIP_RESET_PIN;
    return CHIP_RESET_UNKNOWN;
}

const char *chip_reset_name(chip_reset_t reason)
{
    static const char *const name[] = {
        "unknown", "power_up", "brown_out", "watchdog", "software", "reset_pin"};
    return name[((unsigned)reason < (sizeof(name) / sizeof(name[0]))) ? (unsigned)reason : 0u];
}

#ifndef CHIP_SUPPLY_HOST_TEST
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

#define CHANNEL_VREF 17u
#define CHANNEL_TEMP 18u
#define SETTLE_LOOPS 1000u      /* more than the 10 us of the ADC and its sensors */
#define WAIT_LOOPS   100000u    /* far more than one conversion */

static chip_supply_t published;
static uint32_t vref_sum, temp_sum, readings, dips;
static uint16_t vref_cal, temp_30c, temp_110c;

static void settle(void)
{
    for(volatile uint32_t i = 0u; i < SETTLE_LOOPS; i++) { }
}

void chip_supply_init(void)
{
    vref_cal = *VREFINT_CAL_ADDR_CMSIS;
    temp_30c = *TEMPSENSOR_CAL1_ADDR_CMSIS;
    temp_110c = *TEMPSENSOR_CAL2_ADDR_CMSIS;
    ADC1->SMPR1 |= ADC_SMPR1_SMP17 | ADC_SMPR1_SMP18; /* the longest: they need 10 us */
    ADC123_COMMON->CCR = (ADC123_COMMON->CCR & ~ADC_CCR_VBATE) | ADC_CCR_TSVREFE;

    /* Supply detector on its second highest level. A dip leaves the pending bit
     * of EXTI line 16; its interrupt stays off in the NVIC. */
    __HAL_RCC_PWR_CLK_ENABLE();
    PWR->CR1 = (PWR->CR1 & ~PWR_CR1_PLS) | PWR_CR1_PLS_LEV6 | PWR_CR1_PVDE;
    EXTI->RTSR |= EXTI_RTSR_TR16;
    EXTI->IMR |= EXTI_IMR_IM16;
    settle();
    EXTI->PR = EXTI_PR_PR16;
}

static bool convert_once(uint32_t channel, uint32_t *sum)
{
    const bool was_on = (ADC1->CR2 & ADC_CR2_ADON) != 0u;
    if(!was_on)
    {
        ADC1->CR2 |= ADC_CR2_ADON;
        settle();
    }
    ADC1->JSQR = channel << ADC_JSQR_JSQ4_Pos;
    ADC1->SR = ~(uint32_t)(ADC_SR_JEOC | ADC_SR_JSTRT);
    ADC1->CR2 |= ADC_CR2_JSWSTART;
    uint32_t left = WAIT_LOOPS;
    while(((ADC1->SR & ADC_SR_JEOC) == 0u) && (left != 0u)) left--;
    if(left != 0u) *sum += ADC1->JDR1;
    if(!was_on) ADC1->CR2 &= ~ADC_CR2_ADON;
    return left != 0u;
}

static void count_dips(void)
{
    if((EXTI->PR & EXTI_PR_PR16) != 0u)
    {
        EXTI->PR = EXTI_PR_PR16;
        dips++;
    }
}

void chip_supply_watch(void)
{
    count_dips();
    taskENTER_CRITICAL();
    published.dips = dips;
    taskEXIT_CRITICAL();
}

void chip_supply_sample(void)
{
    count_dips();
    const bool vref = (readings % 2u) == 0u;
    const bool ok = convert_once(vref ? CHANNEL_VREF : CHANNEL_TEMP, vref ? &vref_sum : &temp_sum);
    readings++;
    if(ok && (readings < (2u * CHIP_SUPPLY_READINGS)))
    {
        taskENTER_CRITICAL();
        published.dips = dips;
        taskEXIT_CRITICAL();
        return;
    }
    chip_supply_t next = {.dips = dips};
    next.valid = ok && chip_supply_convert(vref_sum, temp_sum, vref_cal, temp_30c, temp_110c, &next);
    vref_sum = temp_sum = readings = 0u;
    taskENTER_CRITICAL();
    published = next;
    taskEXIT_CRITICAL();
}

chip_supply_t chip_supply_get(void)
{
    taskENTER_CRITICAL();
    const chip_supply_t copy = published;
    taskEXIT_CRITICAL();
    return copy;
}
#endif
