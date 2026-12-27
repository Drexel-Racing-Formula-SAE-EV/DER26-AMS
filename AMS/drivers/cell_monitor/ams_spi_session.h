/* ams_spi_session.h. Author: Mahad Faisal* (2026) */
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

typedef struct {
    uint32_t (*now_us)(const void *context);
    const void *context;
    uint32_t start_us;
    uint32_t budget_us;
    uint32_t cleanup_reserve_us;
} ams_spi_deadline_t;

/* Unsigned elapsed time also works when the monotonic counter wraps once. */
static inline uint32_t ams_spi_remaining_us(const ams_spi_deadline_t *deadline)
{
    uint32_t elapsed = deadline->now_us(deadline->context) - deadline->start_us;
    return elapsed < deadline->budget_us ? deadline->budget_us - elapsed : 0u;
}

/* Borrowed route, scoped to its owner. The caller provides exclusion from
 * begin through end. The backend may retain CS across transfer segments. */
typedef struct {
    const ams_spi_ops_t *ops;
    void *context;
    const ams_spi_deadline_t *deadline;
    bool open;
    bool own_cs;
    bool selected;
    ams_spi_result_t result;
    ams_spi_status_t cleanup;
} ams_spi_session_t;

static inline uint32_t ams_spi_session_budget_ms(const ams_spi_session_t *s,
                                                 uint32_t timeout_ms)
{
    if(s->deadline == NULL) return timeout_ms;
    uint32_t remaining = ams_spi_remaining_us(s->deadline);
    uint32_t reserved = s->deadline->cleanup_reserve_us;
    if(remaining <= reserved) return 0u;
    uint32_t available_ms = (remaining - reserved) / 1000u;
    return available_ms < timeout_ms ? available_ms : timeout_ms;
}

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
    s->cleanup = AMS_SPI_OK;
    if(s->deadline != NULL && s->deadline->now_us == NULL)
        s->result = (ams_spi_result_t){AMS_SPI_INVALID, AMS_SPI_WIRE_NONE};
    else if(ams_spi_session_budget_ms(s, 1u) == 0u)
        s->result = (ams_spi_result_t){AMS_SPI_TIMEOUT, AMS_SPI_WIRE_NONE};
    else
        s->result = (ams_spi_result_t){s->ops->open(s->context, profile, own_cs), AMS_SPI_WIRE_NONE};
    s->open = s->result.status == AMS_SPI_OK;
    return s->result.status;
}

static inline ams_spi_status_t ams_spi_session_set_cs(ams_spi_session_t *s, bool asserted)
{
    if(s == NULL || !s->open || !s->own_cs) return AMS_SPI_INVALID;
    if(asserted && s->result.status != AMS_SPI_OK) return s->result.status;
    if(asserted && ams_spi_session_budget_ms(s, 1u) == 0u)
    {
        s->result.status = AMS_SPI_TIMEOUT;
        return s->result.status;
    }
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

    if(ams_spi_session_budget_ms(s, timeout_ms) == 0u)
    {
        s->result.status = AMS_SPI_TIMEOUT;
        return s->result.status;
    }
    if(s->own_cs)
    {
        ams_spi_status_t status = ams_spi_session_set_cs(s, true);
        if(status != AMS_SPI_OK) return status;
    }
    /* CS assertion and scheduling can consume part of the remaining budget. */
    timeout_ms = ams_spi_session_budget_ms(s, timeout_ms);
    if(timeout_ms == 0u)
    {
        s->result.status = AMS_SPI_TIMEOUT;
        return s->result.status;
    }
    ams_spi_result_t step = s->ops->transfer(s->context, tx, rx, length, timeout_ms);
    s->result.status = step.status;
    if(step.wire != AMS_SPI_WIRE_NONE) s->result.wire = step.wire;
    if(s->result.status == AMS_SPI_OK && s->deadline != NULL &&
       ams_spi_remaining_us(s->deadline) <= s->deadline->cleanup_reserve_us)
        s->result.status = AMS_SPI_TIMEOUT;
    return s->result.status;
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
    if(s->cleanup == AMS_SPI_OK && s->deadline != NULL &&
       ams_spi_remaining_us(s->deadline) == 0u)
        s->cleanup = AMS_SPI_TIMEOUT;
    s->open = false;
    return s->result.status == AMS_SPI_OK ? s->cleanup : s->result.status;
}

#endif
