/* ams_spi6_transport.h. Author: Mahad Faisal* (2026) */
#ifndef AMS_SPI6_TRANSPORT_H
#define AMS_SPI6_TRANSPORT_H
#include <stdbool.h>
#include "main.h"
#include "config/ams_build_profile.h"
#ifndef AMS_ADBMS_SPI_DMA
#define AMS_ADBMS_SPI_DMA 0
#endif
typedef struct {
    uint32_t started, completed, errors, timeouts, polling, quarantined;
    uint32_t poll_errors, poll_timeouts, fifo_rejections, fifo_failures;
} ams_spi6_dma_stats_t;
#if AMS_ADBMS_SPI_DMA
bool ams_spi6_is_quarantined(const SPI_HandleTypeDef *handle);
#else
static inline bool ams_spi6_is_quarantined(const SPI_HandleTypeDef *handle)
{
    (void)handle;
    return false;
}
#endif

#if AMS_ADBMS_SPI_DMA
ams_spi6_dma_stats_t ams_spi6_dma_stats(void);
void ams_spi6_dma_init(void);
void ams_spi6_dma_irq(void);
HAL_StatusTypeDef ams_spi6_transfer_observed(SPI_HandleTypeDef *handle, uint8_t *tx,
                                            uint8_t *rx, uint16_t length, uint32_t timeout_ms,
                                            bool *clock_attempted);
#else
static inline ams_spi6_dma_stats_t ams_spi6_dma_stats(void)
{
    ams_spi6_dma_stats_t empty={0}; return empty;
}
static inline HAL_StatusTypeDef ams_spi6_transfer_observed(SPI_HandleTypeDef *handle,
    uint8_t *tx, uint8_t *rx, uint16_t length, uint32_t timeout_ms, bool *clock_attempted)
{
    /* Once the vendor driver is called it may have clocked part of the frame. */
    if(clock_attempted != NULL) *clock_attempted = true;
    return rx != NULL ? HAL_SPI_TransmitReceive(handle, tx, rx, length, timeout_ms)
                      : HAL_SPI_Transmit(handle, tx, length, timeout_ms);
}
#endif

static inline HAL_StatusTypeDef ams_spi6_transfer(SPI_HandleTypeDef *handle,
    uint8_t *tx, uint8_t *rx, uint16_t length, uint32_t timeout_ms)
{
    return ams_spi6_transfer_observed(handle, tx, rx, length, timeout_ms, NULL);
}
#endif
