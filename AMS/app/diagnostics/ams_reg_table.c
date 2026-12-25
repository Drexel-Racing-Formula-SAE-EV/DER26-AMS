/* ams_reg_table.c - see ams_reg_table.h. Author: Mahad Faisal* (2026) */
#include "app/diagnostics/ams_reg_table.h"

#include "logic/faults/ams_safety.h"
#include "logic/faults/reg_check.h"
#include "main.h"

#define REG_START_MS 5000u      /* every task has set up its hardware by then */
#define REG_PERIOD_MS 1000u

#define ADC_SETUP (ADC_CR1_RES | ADC_CR1_SCAN | ADC_CR1_DISCEN)
#define CAN_SETUP (CAN_MCR_TTCM | CAN_MCR_ABOM | CAN_MCR_AWUM | CAN_MCR_NART | \
                   CAN_MCR_RFLM | CAN_MCR_TXFP)
/* SPE and the DMA requests change with every transfer. */
#define SPI_SETUP1 (~(uint32_t)SPI_CR1_SPE)
#define SPI_SETUP2 (~(uint32_t)(SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN))
#define ALL UINT32_MAX
#if AMS_CURRENT_STREAM
/* The stream samples channels 3 and 10 for a shorter time than the polled reading,
 * and checks that itself. */
#define ADC1_TIMES (~(uint32_t)ADC_SMPR2_SMP3)
#define ADC2_TIMES (~(uint32_t)ADC_SMPR1_SMP10)
#else
#define ADC1_TIMES ALL
#define ADC2_TIMES ALL
#endif
/* CCMR1, CCMR2, CCER and PSC, ARR. The duty cycles change all the time. */
#define TIMER(n) { "TIM" #n "_MODE", &TIM##n->CCMR1, 3u, ALL }, \
                 { "TIM" #n "_PERIOD", &TIM##n->PSC, 2u, ALL }

/* The place in this table goes to the ECU log in 0x6C4 (at most 31). ECU:
 * app/logging/ecu_event_log.c has the same names. Add at the end only. */
static const reg_entry_t table[] = {
    { "CAN_BTR", &CAN1->BTR, 1u, ALL },
    { "CAN_MCR", &CAN1->MCR, 1u, CAN_SETUP },
    { "CAN_FILTER_MODE", &CAN1->FM1R, 1u, ALL },
    { "CAN_FILTER_SCALE", &CAN1->FS1R, 1u, ALL },
    { "CAN_FILTER_FIFO", &CAN1->FFA1R, 1u, ALL },
    { "CAN_FILTER_ON", &CAN1->FA1R, 1u, ALL },
    { "CAN_FILTERS", &CAN1->sFilterRegister[0].FR1, 28u, ALL },
    { "ADC1_CR1", &ADC1->CR1, 1u, ADC_SETUP },
    { "ADC1_SAMPLE_TIME", &ADC1->SMPR1, 2u, ADC1_TIMES },
    { "ADC2_CR1", &ADC2->CR1, 1u, ADC_SETUP },
    { "ADC2_SAMPLE_TIME", &ADC2->SMPR1, 2u, ADC2_TIMES },
    { "ADC_CLOCK", &ADC123_COMMON->CCR, 1u, ADC_CCR_ADCPRE },
    { "SPI6_CR1", &SPI6->CR1, 1u, SPI_SETUP1 },
    { "SPI6_CR2", &SPI6->CR2, 1u, SPI_SETUP2 },
    TIMER(1), TIMER(2), TIMER(3), TIMER(4), TIMER(5),
    { "GPIOA_MODE", &GPIOA->MODER, 1u, ALL },
    { "GPIOB_MODE", &GPIOB->MODER, 1u, ALL },
    { "GPIOC_MODE", &GPIOC->MODER, 1u, ALL },
    { "GPIOD_MODE", &GPIOD->MODER, 1u, ALL },
    { "GPIOE_MODE", &GPIOE->MODER, 1u, ALL },
    { "GPIOF_MODE", &GPIOF->MODER, 1u, ALL },
    { "GPIOG_MODE", &GPIOG->MODER, 1u, ALL },
};
_Static_assert((sizeof(table) / sizeof(table[0])) <= 31u, "0x6C4 has five bits for the number");

static void report(void *context, uint8_t number, const char *name, uint32_t was, uint32_t is)
{
    app_data_t *const data = (app_data_t *)context;
    (void)name;
    data->reg_changed = number;
    ams_fault_log_event(AMS_FAULT_LOG_REGISTER_CHANGED, number, was, is);
}

void ams_reg_check_poll(app_data_t *data, uint32_t now_ms)
{
    static reg_check_t check;
    static uint32_t last_ms;
    if((now_ms < REG_START_MS) || ((uint32_t)(now_ms - last_ms) < REG_PERIOD_MS))
    {
        return;
    }
    last_ms = now_ms;
    data->brownout_code = reg_brownout_code(FLASH->OPTCR);
    reg_check_run(&check, table, (uint8_t)(sizeof(table) / sizeof(table[0])), report, data);
}
