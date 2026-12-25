/*
 * chip_supply.h - the processor's own supply voltage and temperature, and how
 * often the supply dipped. IDENTICAL COPY in DER26-AMS and DER26-ECU.
 * Author: Mahad Faisal* (2026)
 *
 * For the log only: nothing acts on it and no measurement is corrected with it.
 */
#ifndef CHIP_SUPPLY_H
#define CHIP_SUPPLY_H
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    bool valid;
    uint16_t supply_mv;      /* analog supply, 3300 is what the scaling assumes */
    int16_t temp_deci_c;
    uint32_t dips;           /* below about 2.9 V since start; the 3.3 V rail */
} chip_supply_t;

#define CHIP_SUPPLY_READINGS 5u /* of each kind in one published value */

void chip_supply_init(void);
/* Ten times a second, from the task that owns ADC1 and between its own
 * readings. One extra conversion, about 30 us. */
void chip_supply_sample(void);
/* Instead of it while ADC1 is busy: only counts the dips, the rest stays as it is. */
void chip_supply_watch(void);
chip_supply_t chip_supply_get(void);

/* The sums of CHIP_SUPPLY_READINGS raw readings and the factory calibration. */
bool chip_supply_convert(uint32_t vref_sum, uint32_t temp_sum, uint16_t vref_cal,
                         uint16_t temp_30c, uint16_t temp_110c, chip_supply_t *out);

/* Why the chip restarted, from the top byte of RCC_CSR. */
typedef enum
{
    CHIP_RESET_UNKNOWN = 0,
    CHIP_RESET_POWER_UP,
    CHIP_RESET_BROWN_OUT,    /* supply below the brown-out level, not off */
    CHIP_RESET_WATCHDOG,
    CHIP_RESET_SOFTWARE,     /* also after a caught crash */
    CHIP_RESET_PIN           /* reset button or debugger */
} chip_reset_t;
chip_reset_t chip_reset_reason(uint8_t csr_top);
const char *chip_reset_name(chip_reset_t reason);
#endif
