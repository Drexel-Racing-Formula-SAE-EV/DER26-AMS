/* ams_spi6_board.h. Author: Mahad Faisal* (2026) */
#ifndef AMS_SPI6_BOARD_H
#define AMS_SPI6_BOARD_H

#include <stdbool.h>
#include "drivers/cell_monitor/ams_spi6_transport.h"
#include "drivers/cell_monitor/ams_spi_session.h"

/* STM32F7 board-specific operations. Callers hold the existing SPI lock.
 * STCOMM uses the fixed slow divider for the downstream mux bus. */
static inline ams_spi_status_t ams_spi6_chip_select(SPI_HandleTypeDef *handle,
                                                    GPIO_TypeDef *port, uint16_t pin,
                                                    GPIO_PinState state)
{
    if(port == NULL || pin == 0u || (state != GPIO_PIN_SET && state != GPIO_PIN_RESET))
        return AMS_SPI_INVALID;
    /* Cleanup may always release CS. Quarantine prevents new assertions. */
    if(state == GPIO_PIN_RESET && ams_spi6_is_quarantined(handle))
        return AMS_SPI_QUARANTINED;
    HAL_GPIO_WritePin(port, pin, state);
    return AMS_SPI_OK;
}

static inline GPIO_PinState ams_spi6_chip_select_state(GPIO_TypeDef *port, uint16_t pin)
{
    return HAL_GPIO_ReadPin(port, pin);
}

/* Temporary PE4/PF4 service probe. Its pin mapping is independent of the
 * configured chain, but PE4 can be wired to the bus and must honor quarantine. */
static inline ams_spi_status_t ams_spi6_candidate_pins_enter(SPI_HandleTypeDef *handle)
{
    if(ams_spi6_is_quarantined(handle)) return AMS_SPI_QUARANTINED;
    (void)ams_spi6_chip_select(handle, GPIOE, GPIO_PIN_4, GPIO_PIN_SET);
    (void)ams_spi6_chip_select(handle, GPIOF, GPIO_PIN_4, GPIO_PIN_SET);
    GPIO_InitTypeDef gpio = {
        .Pin = GPIO_PIN_4, .Mode = GPIO_MODE_OUTPUT_PP,
        .Pull = GPIO_NOPULL, .Speed = GPIO_SPEED_FREQ_LOW
    };
    HAL_GPIO_Init(GPIOF, &gpio);
    return AMS_SPI_OK;
}

static inline ams_spi_status_t ams_spi6_candidate_pin(SPI_HandleTypeDef *handle,
                                                      bool alternate, bool asserted)
{
    return ams_spi6_chip_select(handle, alternate ? GPIOF : GPIOE, GPIO_PIN_4,
                               asserted ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static inline void ams_spi6_candidate_pins_leave(SPI_HandleTypeDef *handle)
{
    (void)ams_spi6_candidate_pin(handle, false, false);
    (void)ams_spi6_candidate_pin(handle, true, false);
    GPIO_InitTypeDef gpio = {.Pin = GPIO_PIN_4, .Mode = GPIO_MODE_ANALOG, .Pull = GPIO_NOPULL};
    HAL_GPIO_Init(GPIOF, &gpio);
}

typedef struct {
    uint32_t cr1, cr2, prescaler;
} ams_spi6_clock_scope_t;

static inline HAL_StatusTypeDef ams_spi6_comm_clock_enter(SPI_HandleTypeDef *h,
                                                   ams_spi6_clock_scope_t *saved)
{
    if(ams_spi6_is_quarantined(h)) return HAL_ERROR;
    if(h->Instance != SPI6 || h->State != HAL_SPI_STATE_READY || h->Lock != HAL_UNLOCKED ||
       (h->Instance->SR & SPI_SR_BSY) ||
       (h->Instance->CR2 & (SPI_CR2_RXDMAEN|SPI_CR2_TXDMAEN))) return HAL_BUSY;
    saved->cr1=h->Instance->CR1;
    saved->cr2=h->Instance->CR2;
    saved->prescaler=h->Init.BaudRatePrescaler;
    h->Instance->CR1=saved->cr1 & ~SPI_CR1_SPE;
    h->Instance->CR1=(saved->cr1 & ~(SPI_CR1_BR|SPI_CR1_SPE)) | SPI_BAUDRATEPRESCALER_256;
    h->Init.BaudRatePrescaler=SPI_BAUDRATEPRESCALER_256;
    if(saved->cr1 & SPI_CR1_SPE) h->Instance->CR1 |= SPI_CR1_SPE;
    return HAL_OK;
}

static inline HAL_StatusTypeDef ams_spi6_comm_clock_leave(SPI_HandleTypeDef *h,
    const ams_spi6_clock_scope_t *saved, HAL_StatusTypeDef result)
{
    /* Never retime an active DMA transfer. The transport normally quiesces it
     * before returning. A violation remains an error and invalidates the link. */
    if(ams_spi6_is_quarantined(h) ||
       (h->Instance->CR2 & (SPI_CR2_RXDMAEN|SPI_CR2_TXDMAEN)) != 0u) return HAL_ERROR;
    bool busy = (h->Instance->SR & SPI_SR_BSY) != 0u;
#if AMS_SPI6_CHECKED
    /* Checked transfers already reset owned, failed hardware. */
    (void)result;
    if(busy) return HAL_ERROR;
#else
    if(result != HAL_OK || busy) {
        /* A failed polling transfer can leave BSY/handle state set. Stop the
         * peripheral before restoring BR; no unbounded HAL abort/reinit. */
        __HAL_RCC_SPI6_FORCE_RESET();
        (void)RCC->APB2RSTR;
        __HAL_RCC_SPI6_RELEASE_RESET();
        h->Instance->CR2=saved->cr2;
        h->State=HAL_SPI_STATE_READY;
    }
#endif
    h->Instance->CR1 &= ~SPI_CR1_SPE;
    h->Instance->CR1=saved->cr1 & ~SPI_CR1_SPE;
    h->Init.BaudRatePrescaler=saved->prescaler;
    if(saved->cr1 & SPI_CR1_SPE) h->Instance->CR1 |= SPI_CR1_SPE;
    return busy ? HAL_ERROR : HAL_OK;
}

/* One binding lives on the owner's stack for the duration of a session. */
typedef struct {
    SPI_HandleTypeDef *handle;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
    bool comm_clock;
    ams_spi6_clock_scope_t saved_clock;
} ams_spi6_board_port_t;

static inline ams_spi_status_t ams_spi6_from_hal(HAL_StatusTypeDef status)
{
    switch(status)
    {
        case HAL_OK: return AMS_SPI_OK;
        case HAL_BUSY: return AMS_SPI_BUSY;
        case HAL_TIMEOUT: return AMS_SPI_TIMEOUT;
        default: return AMS_SPI_HW_ERROR;
    }
}

static inline HAL_StatusTypeDef ams_spi6_to_hal(ams_spi_status_t status)
{
    switch(status)
    {
        case AMS_SPI_OK: return HAL_OK;
        case AMS_SPI_BUSY: return HAL_BUSY;
        case AMS_SPI_TIMEOUT: return HAL_TIMEOUT;
        default: return HAL_ERROR;
    }
}

static inline ams_spi_status_t ams_spi6_board_open(void *context, ams_spi_profile_t profile,
                                                   bool own_cs)
{
    ams_spi6_board_port_t *port = context;
    if(port->handle == NULL || (own_cs && (port->cs_port == NULL || port->cs_pin == 0u)) ||
       (profile == AMS_SPI_COMM && !own_cs))
        return AMS_SPI_INVALID;
    if(ams_spi6_is_quarantined(port->handle)) return AMS_SPI_QUARANTINED;

    port->comm_clock = profile == AMS_SPI_COMM;
    if(!port->comm_clock) return AMS_SPI_OK;
    if(ams_spi6_chip_select_state(port->cs_port, port->cs_pin) != GPIO_PIN_SET) return AMS_SPI_BUSY;
    return ams_spi6_from_hal(ams_spi6_comm_clock_enter(port->handle, &port->saved_clock));
}

static inline ams_spi_status_t ams_spi6_board_select(void *context, bool asserted)
{
    ams_spi6_board_port_t *port = context;
    return ams_spi6_chip_select(port->handle, port->cs_port, port->cs_pin,
                               asserted ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static inline ams_spi_result_t ams_spi6_board_transfer(void *context, uint8_t *tx,
                                                      uint8_t *rx, uint16_t length,
                                                      uint32_t timeout_ms)
{
    ams_spi6_board_port_t *port = context;
    if(ams_spi6_is_quarantined(port->handle))
        return (ams_spi_result_t){AMS_SPI_QUARANTINED, AMS_SPI_WIRE_NONE};
    bool clock_attempted = false;
    ams_spi_status_t status = ams_spi6_from_hal(
        ams_spi6_transfer_observed(port->handle, tx, rx, length, timeout_ms, &clock_attempted));
    ams_spi_wire_t wire = status == AMS_SPI_OK ? AMS_SPI_WIRE_COMPLETE :
                         clock_attempted ? AMS_SPI_WIRE_UNKNOWN : AMS_SPI_WIRE_NONE;
    return (ams_spi_result_t){status, wire};
}

static inline ams_spi_status_t ams_spi6_board_close(void *context, ams_spi_status_t cause)
{
    ams_spi6_board_port_t *port = context;
    if(!port->comm_clock) return AMS_SPI_OK;
    return ams_spi6_from_hal(
        ams_spi6_comm_clock_leave(port->handle, &port->saved_clock, ams_spi6_to_hal(cause)));
}

/* APB2 is bounded by 108 MHz. The timeout keeps the current policy margin.
 * The activity estimate deliberately rounds down to a wire-time lower bound. */
static inline uint32_t ams_spi6_frame_cycles(const SPI_HandleTypeDef *handle, uint16_t bytes)
{
    uint32_t divisor = 1u << (((handle->Init.BaudRatePrescaler & SPI_CR1_BR) >> 3u) + 1u);
    return (uint32_t)bytes * 8u * divisor;
}

static inline uint32_t ams_spi6_frame_timeout_ms(const SPI_HandleTypeDef *handle, uint16_t bytes)
{
    return 2u + (ams_spi6_frame_cycles(handle, bytes) + 107999u) / 108000u;
}

static inline uint32_t ams_spi6_frame_min_wire_us(const SPI_HandleTypeDef *handle, uint16_t bytes)
{
    if(handle->Instance != SPI6 || handle->Init.DataSize != SPI_DATASIZE_8BIT) return 0u;
    return ams_spi6_frame_cycles(handle, bytes) / 108u;
}

static inline const ams_spi_ops_t *ams_spi6_board_operations(void)
{
    static const ams_spi_ops_t ops = {
        ams_spi6_board_open, ams_spi6_board_select, ams_spi6_board_transfer, ams_spi6_board_close
    };
    return &ops;
}

#endif
