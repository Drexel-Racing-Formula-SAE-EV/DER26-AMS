/*
 * cell_port.h
 * Author: Mahad Faisal* (2026)
 *
 * What the cell monitor library needs from the board it runs on: the SPI bus with a chip
 * select for each end of the chain, a clock and a short wait. The library itself knows no
 * ST type and no RTOS. The board side is drivers/cell_monitor_board.c; the PC test has its own.
 */
#ifndef CELL_PORT_H
#define CELL_PORT_H

#include <stdbool.h>
#include <stdint.h>
#include "drivers/cell_monitor/ams_spi_session.h"
#include "drivers/cell_monitor/cell_result.h"

#define CELL_WAIT_FOREVER UINT32_MAX

typedef struct {
    /* One SPI session: open, chip select, bytes, close. */
    ams_spi_ops_t spi;
    /* The context of the SPI session for one end of the chain (0 is A, 1 is B), or NULL if
     * that end is not wired. One session runs at a time, inside lock/unlock. */
    void *(*end)(void *board, unsigned end);
    /* How long a frame may take at most, and how long it takes at least on the wire. */
    uint32_t (*frame_timeout_ms)(void *board, uint16_t bytes);
    uint32_t (*frame_min_us)(void *board, uint16_t bytes);

    /* The bus is shared with other users. The same task may lock again. False: not in time. */
    bool (*lock)(void *board, uint32_t wait_ms);
    void (*unlock)(void *board);

    uint32_t (*now_ms)(void *board);      /* also runs before the scheduler starts */
    uint32_t (*stamp_ms)(void *board);    /* the clock for "this reading was taken at" */

    /* A short wait that does not give the CPU away. CELL_TIMEOUT: the timer stands still. */
    cell_result_t (*wait_us)(void *board, uint16_t us);
    /* The same timer as a stop watch, for the time of a conversion. */
    bool (*timer_ready)(void *board);
    void (*timer_start)(void *board);
    uint32_t (*timer_us)(void *board);
} cell_port_t;

#endif
