/*
 * cell_monitor_board.h
 * Author: Mahad Faisal* (2026)
 *
 * The AMS side of the cell monitor library: its settings, SPI6, two chip selects and the
 * microsecond timer.
 */
#ifndef CELL_MONITOR_BOARD_H
#define CELL_MONITOR_BOARD_H

#include "stm32f7xx_hal.h"
#include "config/ams_build_profile.h"
#include "drivers/cell_monitor/cell_monitor.h"
#include "drivers/cell_monitor/ams_spi6_board.h"

typedef struct {
    ams_spi6_board_port_t end[2];     /* the two ends of the chain, A and B */
    TIM_HandleTypeDef *timer;         /* counts microseconds, 16 bits are enough */
} cell_board_t;

extern const cell_port_t cell_board_port;

/* The settings of this build. The AMS switches end here; the library has none. */
static inline cell_config_t cell_board_settings(uint8_t chips, uint8_t chain_length,
                                                uint8_t cells_per_chip, adbms_string end)
{
    return (cell_config_t){
        .chips = chips,
        .chain_length = chain_length,
        .cells_per_chip = cells_per_chip,
        .end = end,
        .filter = AMS_ADBMS_IIR_FC,
        .read_average = AMS_ENABLE_ADBMS_AVG8_VOLTAGE,
        .read_filtered = AMS_ENABLE_ADBMS_FILTERED_VOLTAGE,
        .averages_every = (AMS_ESTIMATOR_VOLTAGE_SOURCE != AMS_ESTIMATOR_VOLTAGE_SOURCE_RAW) ? 1u :
                          AMS_ADBMS_OPTIONAL_PRODUCT_DIVISOR,
        /* One try while the Rev5 100-ohm pull-ups are not electrically validated. */
        .mux_tries = AMS_TEMP_PULLUPS_TARGET_VALIDATED ? 2u : 1u,
        .read_tries = AMS_TEST_RELAXED ? 5u : 3u,
        .use_part_of_chain = AMS_TEST_RELAXED,
        .compare_converters = AMS_VOLTAGE_MODE != AMS_VOLTAGE_MODE_C_ONLY_MVP,
        .measure_all_the_time = AMS_ENABLE_PERIODIC_S_DIAGNOSTIC && AMS_S_PATH_ECO_VALIDATED,
        .poll_aux = AMS_ADBMS_READY_POLL,
        .allow_discharge_timer = AMS_ENABLE_ADBMS_DISCHARGE_TIMER,
        .check_mux_write = AMS_HW_BRINGUP,
        .power_on_test = AMS_ENABLE_ADBMS_STARTUP_POST,
        .aux_test = AMS_ENABLE_ADBMS_AUX2_REDUNDANCY,
        .thermistor_wire_test = AMS_ENABLE_ADBMS_THERM_OPEN_WIRE_DIAG,
        .aux_max_difference_mv = AMS_ADBMS_AUX2_COMPARE_THRESHOLD_MV,
        .thermistor_wire_min_mv = AMS_ADBMS_THERM_OW_MIN_DELTA_MV,
        .thermistor_wire_return_mv = AMS_ADBMS_THERM_OW_RECOVERY_TOL_MV
    };
}

static inline void cell_board_set(cell_board_t *board, SPI_HandleTypeDef *spi,
                                  GPIO_TypeDef *cs_port_a, uint16_t cs_pin_a,
                                  GPIO_TypeDef *cs_port_b, uint16_t cs_pin_b,
                                  TIM_HandleTypeDef *timer)
{
    *board = (cell_board_t){
        .end = {{.handle = spi, .cs_port = cs_port_a, .cs_pin = cs_pin_a},
                {.handle = spi, .cs_port = cs_port_b, .cs_pin = cs_pin_b}},
        .timer = timer
    };
}

/* Both ends have their SPI and chip select. */
static inline bool cell_board_wired(const cell_board_t *board)
{
    return board->end[0].handle != NULL && board->end[1].handle != NULL &&
           board->end[0].cs_port != NULL && board->end[1].cs_port != NULL &&
           board->end[0].cs_pin != 0u && board->end[1].cs_pin != 0u;
}

/* The board of a chain, or NULL before the chain was set up. */
static inline cell_board_t *cell_board_of(const adbms6830_driver_t *dev)
{
    return dev != NULL && dev->port == &cell_board_port ? dev->board : NULL;
}

static inline SPI_HandleTypeDef *cell_board_spi(const adbms6830_driver_t *dev)
{
    const cell_board_t *board = cell_board_of(dev);
    return board != NULL ? board->end[0].handle : NULL;
}

#endif
