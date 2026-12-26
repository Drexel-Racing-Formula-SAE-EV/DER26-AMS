/*
 * cell_monitor_board.h
 * Author: Mahad Faisal* (2026)
 *
 * The board side of the cell monitor library: SPI6, two chip selects and the microsecond timer.
 */
#ifndef CELL_MONITOR_BOARD_H
#define CELL_MONITOR_BOARD_H

#include "stm32f7xx_hal.h"
#include "drivers/cell_monitor/adbms6830_functions.h"
#include "drivers/cell_monitor/ams_spi6_board.h"

typedef struct {
    ams_spi6_board_port_t end[2];     /* the two ends of the chain, A and B */
    TIM_HandleTypeDef *timer;         /* counts microseconds, 16 bits are enough */
} cell_board_t;

extern const cell_port_t cell_board_port;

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
