/*
 * cell_monitor_board.c
 * Author: Mahad Faisal* (2026)
 */
#include "drivers/cell_monitor_board.h"
#include "cmsis_os2.h"

/* A timer that stands still must not hang the task: give up after this many looks at it. */
#define SPINS_PER_US 256u
#define SPINS_AT_LEAST 1024u

static void *board_end(void *board, unsigned end)
{
    ams_spi6_board_port_t *const port = &((cell_board_t *)board)->end[end];
    return port->handle != NULL && port->cs_port != NULL && port->cs_pin != 0u ? port : NULL;
}

static uint32_t board_frame_timeout_ms(void *board, uint16_t bytes)
{
    return ams_spi6_frame_timeout_ms(((cell_board_t *)board)->end[0].handle, bytes);
}

static uint32_t board_frame_min_us(void *board, uint16_t bytes)
{
    return ams_spi6_frame_min_wire_us(((cell_board_t *)board)->end[0].handle, bytes);
}

static bool board_lock(void *board, uint32_t wait_ms)
{
    (void)board;
    if(wait_ms != CELL_WAIT_FOREVER) return adbms_spi_service_try_lock(wait_ms);
    adbms_spi_lock();
    return true;
}

static void board_unlock(void *board)
{
    (void)board;
    adbms_spi_unlock();
}

static uint32_t board_now_ms(void *board)
{
    (void)board;
    return HAL_GetTick();
}

static uint32_t board_stamp_ms(void *board)
{
    (void)board;
    return osKernelGetTickCount();
}

static bool board_timer_ready(void *board)
{
    const TIM_HandleTypeDef *const timer = ((cell_board_t *)board)->timer;
    return timer != NULL && timer->Instance != NULL;
}

static void board_timer_start(void *board)
{
    __HAL_TIM_SET_COUNTER(((cell_board_t *)board)->timer, 0u);
}

static uint32_t board_timer_us(void *board)
{
    return __HAL_TIM_GET_COUNTER(((cell_board_t *)board)->timer);
}

static cell_result_t board_wait_us(void *board, uint16_t us)
{
    TIM_HandleTypeDef *const timer = ((cell_board_t *)board)->timer;
    const uint32_t budget = SPINS_AT_LEAST + ((uint32_t)us * SPINS_PER_US);
    uint32_t spins = 0u;

    __HAL_TIM_SET_COUNTER(timer, 0);
    while(__HAL_TIM_GET_COUNTER(timer) < us)
    {
        if(spins++ >= budget) return CELL_TIMEOUT;
    }
    return CELL_OK;
}

const cell_port_t cell_board_port = {
    .spi = {ams_spi6_board_open, ams_spi6_board_select, ams_spi6_board_transfer, ams_spi6_board_close},
    .end = board_end,
    .frame_timeout_ms = board_frame_timeout_ms,
    .frame_min_us = board_frame_min_us,
    .lock = board_lock,
    .unlock = board_unlock,
    .now_ms = board_now_ms,
    .stamp_ms = board_stamp_ms,
    .wait_us = board_wait_us,
    .timer_ready = board_timer_ready,
    .timer_start = board_timer_start,
    .timer_us = board_timer_us
};
