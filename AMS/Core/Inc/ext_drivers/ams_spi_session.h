#ifndef AMS_SPI_SESSION_H
#define AMS_SPI_SESSION_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    AMS_SPI_NORMAL,
    AMS_SPI_COMM
} ams_spi_profile_t;

typedef enum {
    AMS_SPI_OK,
    AMS_SPI_INVALID,
    AMS_SPI_BUSY,
    AMS_SPI_TIMEOUT,
    AMS_SPI_HW_ERROR,
    AMS_SPI_QUARANTINED
} ams_spi_status_t;

typedef enum {
    AMS_SPI_WIRE_NONE,
    AMS_SPI_WIRE_COMPLETE,
    AMS_SPI_WIRE_UNKNOWN
} ams_spi_wire_t;

typedef struct {
    ams_spi_status_t status;
    ams_spi_wire_t wire;
} ams_spi_result_t;

typedef struct {
    ams_spi_status_t (*open)(void *context, ams_spi_profile_t profile, bool own_cs);
    ams_spi_status_t (*select)(void *context, bool asserted);
    ams_spi_result_t (*transfer)(void *context, uint8_t *tx, uint8_t *rx,
                                 uint16_t length, uint32_t timeout_ms);
    ams_spi_status_t (*close)(void *context, ams_spi_status_t cause);
} ams_spi_ops_t;

/* Borrowed route, scoped to its owner. The caller provides exclusion from
 * begin through end. The backend may retain CS across transfer segments. */
typedef struct {
    const ams_spi_ops_t *ops;
    void *context;
    bool open;
    bool own_cs;
    bool selected;
    ams_spi_result_t result;
    ams_spi_status_t cleanup;
} ams_spi_session_t;

static inline ams_spi_status_t ams_spi_session_begin(ams_spi_session_t *s,
                                                    ams_spi_profile_t profile,
                                                    bool own_cs)
{
    if(s == NULL || s->ops == NULL || s->ops->open == NULL ||
       s->ops->transfer == NULL || s->ops->close == NULL ||
       (own_cs && s->ops->select == NULL) ||
       (profile != AMS_SPI_NORMAL && profile != AMS_SPI_COMM))
        return AMS_SPI_INVALID;
    if(s->open) return AMS_SPI_BUSY;

    s->own_cs = own_cs;
    s->selected = false;
    s->result = (ams_spi_result_t){s->ops->open(s->context, profile, own_cs), AMS_SPI_WIRE_NONE};
    s->cleanup = AMS_SPI_OK;
    s->open = s->result.status == AMS_SPI_OK;
    return s->result.status;
}

static inline ams_spi_status_t ams_spi_session_set_cs(ams_spi_session_t *s, bool asserted)
{
    if(s == NULL || !s->open || !s->own_cs) return AMS_SPI_INVALID;
    if(asserted && s->result.status != AMS_SPI_OK) return s->result.status;
    if(s->selected != asserted)
    {
        ams_spi_status_t status = s->ops->select(s->context, asserted);
        if(status != AMS_SPI_OK)
        {
            if(asserted) s->result.status = status;
            return status;
        }
        s->selected = asserted;
    }
    return AMS_SPI_OK;
}

static inline ams_spi_status_t ams_spi_session_transfer(ams_spi_session_t *s,
                                                       uint8_t *tx, uint8_t *rx,
                                                       uint16_t length, uint32_t timeout_ms)
{
    if(s == NULL || !s->open) return AMS_SPI_INVALID;
    if(s->result.status != AMS_SPI_OK) return s->result.status;
    if(tx == NULL || length == 0u || timeout_ms == 0u)
    {
        s->result.status = AMS_SPI_INVALID;
        return s->result.status;
    }

    if(s->own_cs)
    {
        ams_spi_status_t status = ams_spi_session_set_cs(s, true);
        if(status != AMS_SPI_OK) return status;
    }
    ams_spi_result_t step = s->ops->transfer(s->context, tx, rx, length, timeout_ms);
    s->result.status = step.status;
    if(step.wire != AMS_SPI_WIRE_NONE) s->result.wire = step.wire;
    return step.status;
}

/* The first operation failure remains visible even when cleanup also fails. */
static inline ams_spi_status_t ams_spi_session_end(ams_spi_session_t *s,
                                                  ams_spi_status_t cause)
{
    if(s == NULL || !s->open) return AMS_SPI_INVALID;
    if(s->result.status == AMS_SPI_OK) s->result.status = cause;
    ams_spi_status_t release = s->selected ? ams_spi_session_set_cs(s, false) : AMS_SPI_OK;
    ams_spi_status_t close = s->ops->close(s->context, s->result.status);
    s->cleanup = release != AMS_SPI_OK ? release : close;
    s->open = false;
    return s->result.status == AMS_SPI_OK ? s->cleanup : s->result.status;
}

#endif
