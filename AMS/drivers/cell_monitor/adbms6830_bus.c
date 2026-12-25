/*
 * adbms6830.c
 *
 *  Created on: May 13, 2025
 *      Author: Mahad Faisal* (current implementation, 2026)
 *      First version by: Brendan Hoag
 */

#include <math.h>
#include <stddef.h>
#include <string.h>
#include "cmsis_os2.h"

#include "drivers/cell_monitor/adbms6830_functions.h"
#include "config/ams_build_profile.h"
#include "drivers/cell_monitor/ams_spi6_board.h"
#include "drivers/cell_monitor/adbms6830_internal.h"

unsigned char shared_buf[BUFSZ] = {0};
static uint8_t write_buf[BUFSZ] = {0};
static uint8_t spi_txrx_tx_buf[BUFSZ] = {0};
static uint8_t spi_txrx_rx_buf[BUFSZ] = {0};

#define ADBMS6830_SPI_DUMMY_BYTE 0xFFu

#define ADBMS6830_DELAY_SPINS_PER_US 256u
#define ADBMS6830_DELAY_BASE_SPINS 1024u
#define ADBMS6830_POLL_SPIN_MARGIN 4096u

/* Clear commands */
static uint8_t CLRCELL[2]       = { 0x07, 0x11 };
static uint8_t CLRAUX [2]       = { 0x07, 0x12 };
static uint8_t CLRSPIN[2]       = { 0x07, 0x16 };
static uint8_t CLRFC[2]         = { 0x07, 0x14 };

/* Poll adc command */
static uint8_t PLADC[2]         = { 0x07, 0x18 };
static uint8_t PLAUT[2]         = { 0x07, 0x19 };
uint8_t adbms6830_PLCADC[2]        = { 0x07, 0x1C };
uint8_t adbms6830_PLSADC[2]        = { 0x07, 0x1D };
uint8_t adbms6830_PLAUX1[2]        = { 0x07, 0x1E };
static uint8_t PLAUX2[2]        = { 0x07, 0x1F };

static uint8_t RSTCC[2]         = { 0x00, 0x2E };
uint8_t adbms6830_SNAP[2]          = { 0x00, 0x2D };
uint8_t adbms6830_UNSNAP[2]        = { 0x00, 0x2F };
static bool adbms6830_string_valid(adbms_string string)
{
    return ((int)string >= (int)STRING_A) && (string <= STRING_B);
}

static bool adbms6830_active_cs_valid(const adbms6830_driver_t *dev)
{
    return (dev != NULL) &&
           adbms6830_string_valid(dev->string) &&
           (dev->cs_port[dev->string] != NULL) &&
           (dev->cs_pin[dev->string] != 0u);
}

bool adbms6830_topology_valid(const adbms6830_driver_t *dev)
{
    return (dev != NULL) &&
           (dev->ics != NULL) &&
           (dev->hspi != NULL) &&
           (dev->num_ics > 0) &&
           (dev->num_ics <= (int)ADBMS6830_MAX_TRACKED_ICS) &&
           (dev->physical_chain_count >= (uint8_t)dev->num_ics) &&
           (dev->physical_chain_count <= ADBMS6830_MAX_PHYSICAL_DEVICES) &&
           (dev->ics_capacity > 0u) &&
           (dev->num_ics <= (int)dev->ics_capacity) &&
           adbms6830_string_valid(dev->write_string) &&
           (dev->cs_port[dev->write_string] != NULL) &&
           (dev->cs_pin[dev->write_string] != 0u) &&
           adbms6830_active_cs_valid(dev);
}

uint16_t adbms6830_expected_ic_mask(const adbms6830_driver_t *dev)
{
    if(!adbms6830_topology_valid(dev))
    {
        return 0u;
    }

    if(dev->num_ics == (int)ADBMS6830_MAX_TRACKED_ICS)
    {
        return UINT16_MAX;
    }

    return (uint16_t)((1UL << (uint8_t)dev->num_ics) - 1UL);
}
static void adbms6830_session_note_activity(adbms6830_driver_t *dev, uint32_t now, uint32_t now_ms);
static void adbms6830_spi_debug_note_tx(adbms6830_driver_t *dev, adbms6830_spi_op_t op, const uint8_t *cmd, const uint8_t *tx, uint16_t tx_len, uint16_t rx_len);
static void adbms6830_spi_debug_note_rx(adbms6830_driver_t *dev, const uint8_t *rx, uint16_t rx_len, HAL_StatusTypeDef status);
static void adbms6830_note_observed_counter(adbms6830_driver_t *dev, uint8_t current_ic, uint8_t observed_counter, bool pec_ok);
static void adbms6830_note_pec_result(adbms6830_driver_t *dev, uint8_t current_ic, bool pec_ok);
static bool adbms6830_cmd_increments_counter(const uint8_t cmd[CMDSZ]);
static bool adbms6830_cmd_resets_counter(const uint8_t cmd[CMDSZ]);



uint32_t adbms6830_runtime_time_us(const adbms6830_driver_t *dev)
{
    if((dev != NULL) && (dev->time_us_fn != NULL))
    {
        return dev->time_us_fn(dev->runtime_hook_ctx);
    }
    return HAL_GetTick() * 1000u;
}

static uint32_t adbms6830_spi_time_us(const void *context)
{
    return adbms6830_runtime_time_us(context);
}

void adbms6830_link_forget(adbms6830_driver_t *dev)
{
    dev->diagnostic_integrity_epoch++;
    dev->wake.reference_known = false;
    dev->wake.activity_valid = false;
    dev->wake.verified = false;
    dev->status_conversion_pending = false;
}

static bool adbms6830_link_matches(const adbms6830_driver_t *dev)
{
    return (dev->wake.string == dev->string) &&
           (dev->wake.physical_count == dev->physical_chain_count) &&
           (dev->wake.logical_count == (uint8_t)dev->num_ics);
}

/* Any verified reply proves a valid command reached the complete chain.
 * REFON persists while commands service the >=1.8 s watchdog; use 1 s.
 * Expired evidence cannot be revived by an unrelated successful read. */
static bool adbms6830_reference_live(const adbms6830_driver_t *dev)
{
    return dev->wake.reference_known && adbms6830_link_matches(dev) &&
        (uint32_t)(HAL_GetTick()-dev->wake.reference_keepalive_ms) < 1000u;
}

/* One physical-activity decision for standalone and coherent transfers.
 * The microsecond clock owns the 3 ms idle limit. The independent HAL clock
 * only rejects an old proof that aliases after a full microsecond wrap.
 * activity_ms is deliberately sampled BEFORE the frame, so it must not be
 * used as a second 3 ms idle test (wire time + tick rounding are not idle).
 * A one-second coarse ceiling is far below the ~4295 s microsecond wrap;
 * it cannot extend the fine-clock guard. Clock-hook changes invalidate proof.
 */
bool adbms6830_link_recent(const adbms6830_driver_t *dev,
                                uint32_t now_us, uint32_t now_ms)
{
    return dev->wake.activity_valid && adbms6830_link_matches(dev) &&
           ((uint32_t)(now_ms - dev->wake.activity_ms) < 1000u) &&
           ((uint32_t)(now_us - dev->wake.activity_us) < AMS_ADBMS_SESSION_GUARD_US);
}

static void adbms6830_session_note_activity(adbms6830_driver_t *dev, uint32_t now, uint32_t now_ms)
{
    if(dev == NULL) return;
    /* Record physical traffic even outside a logical SNAP/read session. */
    dev->wake.activity_us = now;
    dev->wake.activity_ms = now_ms;
    dev->wake.activity_valid = true;
    dev->wake.string = dev->string;
    dev->wake.physical_count = dev->physical_chain_count;
    dev->wake.logical_count = (uint8_t)dev->num_ics;
    if(dev->session.active)
    {
        /* last/max gap are sampled by require_awake BEFORE the next frame.
         * Do not overwrite idle-gap telemetry with frame-to-frame duration. */
        dev->session.last_activity_us = now;
    }
}

void adbms6830_session_open(adbms6830_driver_t *dev)
{
    uint32_t now;

    if(dev == NULL)
    {
        return;
    }

    now = adbms6830_runtime_time_us(dev);
    dev->session.active = true;
    dev->session.coherent_snapshot_active = false;
    dev->session.session_id++;
    if(dev->session.session_id == 0u)
    {
        dev->session.session_id = 1u;
    }
    if(dev->session.session_count != UINT32_MAX)
    {
        dev->session.session_count++;
    }
    dev->session.start_us = now;
    dev->session.last_activity_us = now;
    dev->session.last_gap_us = 0u;
}

void adbms6830_session_close(adbms6830_driver_t *dev)
{
    uint32_t now;
    uint32_t duration;

    if((dev == NULL) || !dev->session.active)
    {
        return;
    }

    now = adbms6830_runtime_time_us(dev);
    if((now != 0u) && (dev->session.start_us != 0u))
    {
        duration = now - dev->session.start_us;
        dev->session.last_duration_us = duration;
        if(duration > dev->session.max_duration_us)
        {
            dev->session.max_duration_us = duration;
        }
    }
    dev->session.active = false;
    dev->session.coherent_snapshot_active = false;
}

HAL_StatusTypeDef adbms6830_session_require_awake(adbms6830_driver_t *dev)
{
#if AMS_ENABLE_ADBMS_AWAKE_SESSION
    uint32_t now;
    uint32_t gap;

    if((dev == NULL) || !dev->session.active)
    {
        return HAL_ERROR;
    }

    /* Bench/service-only one-shot timing injection. Normal mode lets the
     * guard detect the deliberately over-idle gap and restart a coherent
     * epoch. Raw mode bypasses the guard exactly once to exercise the actual
     * PEC/read-fault path after an over-idle serial interval. */
    if(dev->session.inject_gap_us_once != 0u)
    {
        uint32_t injected = dev->session.inject_gap_us_once;
        bool bypass = dev->session.inject_bypass_guard_once;
        dev->session.inject_gap_us_once = 0u;
        dev->session.inject_bypass_guard_once = false;
        dev->session.last_injected_gap_us = injected;
        if(dev->session.injected_gap_count != UINT32_MAX)
        {
            dev->session.injected_gap_count++;
        }
        if(adbms6830_wait_cooperative(dev, injected) != HAL_OK)
        {
            return HAL_BUSY;
        }
        if(bypass)
        {
            return HAL_OK;
        }
    }

    now = adbms6830_runtime_time_us(dev);
    gap = now - dev->wake.activity_us;
    dev->session.last_gap_us = gap;
    if(gap > dev->session.max_gap_us)
    {
        dev->session.max_gap_us = gap;
    }

    if(adbms6830_link_recent(dev, now, HAL_GetTick()))
    {
        /* This guard is deliberately advisory, not a scheduler lock. A higher
         * priority task or ISR can still preempt between this check and the
         * following SPI transaction. The target-qualified guard therefore
         * includes measured preemption margin; any residual check/act race is
         * detected by PEC/counter integrity and causes the coherent epoch to be
         * discarded/retried, with persistent read faults qualified over scans.
         * Do not close this race by masking safety interrupts. */
        return adbms6830_wakeup_checked(dev);
    }

    if(dev->session.guard_expiry_count != UINT32_MAX)
    {
        dev->session.guard_expiry_count++;
    }

    /* Never splice two wake epochs into one coherent SNAP image.  The caller
     * must discard and restart the full snapshot. */
    if(dev->session.coherent_snapshot_active)
    {
        return HAL_BUSY;
    }

    if(adbms6830_wakeup_checked(dev) != HAL_OK)
    {
        return HAL_ERROR;
    }
    if(dev->session.guard_rewake_count != UINT32_MAX)
    {
        dev->session.guard_rewake_count++;
    }
    /* wake_train records conservative physical activity; never refresh it
     * from a potentially delayed software completion timestamp. */
#else
    (void)dev;
#endif
    return HAL_OK;
}

HAL_StatusTypeDef adbms6830_read_session_begin(
    adbms6830_driver_t *dev, bool *owned)
{
    HAL_StatusTypeDef status;

    if((dev == NULL) || (owned == NULL))
    {
        return HAL_ERROR;
    }
    *owned = false;
#if AMS_ENABLE_ADBMS_AWAKE_SESSION
    if(dev->session.active)
    {
        return adbms6830_session_require_awake(dev);
    }

    status = adbms6830_wakeup_checked(dev);
    if(status == HAL_OK)
    {
        adbms6830_session_open(dev);
        *owned = true;
    }
    return status;
#else
    (void)status;
    /* Legacy/diagnostic build: rd48_checked retains its per-read wake. */
    return HAL_OK;
#endif
}

void adbms6830_read_session_end(adbms6830_driver_t *dev, bool owned)
{
#if AMS_ENABLE_ADBMS_AWAKE_SESSION
    if(owned)
    {
        adbms6830_session_close(dev);
    }
#else
    (void)dev;
    (void)owned;
#endif
}

HAL_StatusTypeDef adbms6830_transaction_session_begin(adbms6830_driver_t *dev,
                                                     bool *owned)
{
    return adbms6830_read_session_begin(dev, owned);
}

void adbms6830_transaction_session_end(adbms6830_driver_t *dev, bool owned)
{
    adbms6830_read_session_end(dev, owned);
}

static uint16_t adbms6830_min_u16(uint16_t a, uint16_t b)
{
    return (a < b) ? a : b;
}

void adbms6830_increment_u32_sat(uint32_t *value)
{
    if((value != NULL) && (*value != UINT32_MAX))
    {
        (*value)++;
    }
}

bool adbms6830_last_read_integrity_ok(const adbms6830_driver_t *dev)
{
    uint16_t expected_mask = adbms6830_expected_ic_mask(dev);

    return (expected_mask != 0u) &&
           (dev->health.last_pec_pass_mask == expected_mask) &&
           (dev->health.last_pec_fail_mask == 0u) &&
           (dev->health.last_cmd_counter_mismatch_mask == 0u);
}

static void adbms6830_note_pec_result(adbms6830_driver_t *dev, uint8_t current_ic, bool pec_ok)
{
    uint16_t bit;

    if((dev == NULL) || (current_ic >= ADBMS6830_MAX_TRACKED_ICS))
    {
        return;
    }

    bit = (uint16_t)(1u << current_ic);
    if(pec_ok)
    {
        dev->health.last_pec_pass_mask |= bit;
        adbms6830_increment_u32_sat(&dev->health.pec_pass_count[current_ic]);
    }
    else
    {
        dev->health.last_pec_fail_mask |= bit;
        dev->health.sticky_pec_fail_mask |= bit;
        adbms6830_increment_u32_sat(&dev->health.pec_fail_count[current_ic]);
    }
}

static uint8_t adbms6830_counter_next(uint8_t current)
{
    current &= 0x3Fu;
    if(current == 0u)
    {
        return 1u;
    }
    if(current >= 63u)
    {
        return 1u;
    }
    return (uint8_t)(current + 1u);
}

void adbms6830_note_counter_reset(adbms6830_driver_t *dev)
{
    if(dev == NULL)
    {
        return;
    }

    dev->spi_debug.cmd_counter_expected_mask = 0u;
    dev->spi_debug.cmd_counter_mismatch_mask = 0u;
    for(uint8_t ic = 0u; ic < ADBMS6830_MAX_TRACKED_ICS; ic++)
    {
        dev->spi_debug.expected_cmd_counter[ic] = 0u;
        if(ic < (uint8_t)dev->num_ics)
        {
            dev->spi_debug.cmd_counter_expected_mask |= (uint16_t)(1u << ic);
        }
    }
}

void adbms6830_note_counter_increment(adbms6830_driver_t *dev)
{
    if(dev == NULL)
    {
        return;
    }

    for(uint8_t ic = 0u; (ic < (uint8_t)dev->num_ics) && (ic < ADBMS6830_MAX_TRACKED_ICS); ic++)
    {
        if((dev->spi_debug.cmd_counter_expected_mask & (uint16_t)(1u << ic)) != 0u)
        {
            dev->spi_debug.expected_cmd_counter[ic] =
                adbms6830_counter_next(dev->spi_debug.expected_cmd_counter[ic]);
        }
    }
}

void adbms6830_note_external_counter_increments(adbms6830_driver_t *dev,
                                                 uint8_t increment_count)
{
    if(!adbms6830_topology_valid(dev))
    {
        return;
    }

    for(uint8_t i = 0u; i < increment_count; i++)
    {
        adbms6830_note_counter_increment(dev);
    }
}

void adbms6830_resync_command_counter_tracking(adbms6830_driver_t *dev)
{
    if(!adbms6830_topology_valid(dev))
    {
        return;
    }

    /* A timeout cannot prove whether a correctly PEC-protected command
     * reached zero, some, or all remote devices. Let the next valid packet
     * establish each IC's observed counter independently. */
    dev->spi_debug.cmd_counter_expected_mask = 0u;
    dev->spi_debug.cmd_counter_mismatch_mask = 0u;
    dev->health.last_cmd_counter_mismatch_mask = 0u;
    memset(dev->spi_debug.expected_cmd_counter,
           0,
           sizeof(dev->spi_debug.expected_cmd_counter));
}

static void adbms6830_note_observed_counter(adbms6830_driver_t *dev,
                                            uint8_t current_ic,
                                            uint8_t observed_counter,
                                            bool pec_ok)
{
    uint16_t bit;

    if((dev == NULL) || (current_ic >= ADBMS6830_MAX_TRACKED_ICS) || !pec_ok)
    {
        return;
    }

    bit = (uint16_t)(1u << current_ic);
    observed_counter &= 0x3Fu;
    dev->spi_debug.cmd_counter_seen_mask |= bit;

    if((dev->spi_debug.cmd_counter_expected_mask & bit) == 0u)
    {
        dev->spi_debug.expected_cmd_counter[current_ic] = observed_counter;
        dev->spi_debug.cmd_counter_expected_mask |= bit;
        return;
    }

    if(dev->spi_debug.expected_cmd_counter[current_ic] != observed_counter)
    {
        dev->health.suspect_reset_mask |= bit;
        dev->spi_debug.cmd_counter_mismatch_mask |= bit;
        adbms6830_increment_u32_sat(&dev->spi_debug.cmd_counter_error_count);
        adbms6830_increment_u32_sat(&dev->spi_debug.error_count);
        dev->health.last_cmd_counter_mismatch_mask |= bit;
        dev->health.sticky_cmd_counter_mismatch_mask |= bit;
        adbms6830_increment_u32_sat(
            &dev->health.cmd_counter_mismatch_count[current_ic]);
        dev->spi_debug.expected_cmd_counter[current_ic] = observed_counter;
    }
    else
    {
        dev->spi_debug.cmd_counter_mismatch_mask &= (uint16_t)~bit;
    }
}

static bool adbms6830_cmd_resets_counter(const uint8_t cmd[CMDSZ])
{
    if(cmd == NULL)
    {
        return false;
    }

    return ((cmd[0] == adbms6830_SRST[0]) && (cmd[1] == adbms6830_SRST[1])) ||
           ((cmd[0] == RSTCC[0]) && (cmd[1] == RSTCC[1]));
}

static bool adbms6830_cmd_increments_counter(const uint8_t cmd[CMDSZ])
{
    if(cmd == NULL)
    {
        return false;
    }

    if(adbms6830_cmd_resets_counter(cmd))
    {
        return false;
    }

    if(((cmd[0] == adbms6830_SNAP[0]) && (cmd[1] == adbms6830_SNAP[1])) ||
       ((cmd[0] == adbms6830_UNSNAP[0]) && (cmd[1] == adbms6830_UNSNAP[1])) ||
       ((cmd[0] == adbms6830_MUTE[0]) && (cmd[1] == adbms6830_MUTE[1])) ||
       ((cmd[0] == adbms6830_UNMUTE[0]) && (cmd[1] == adbms6830_UNMUTE[1])))
    {
        return true;
    }

    /* ADC/aux commands are encoded families with option bits in cmd[1]. */
    if((cmd[0] == 0x01u) || (cmd[0] == 0x02u) || (cmd[0] == 0x03u) || (cmd[0] == 0x04u) ||
       (cmd[0] == 0x05u) || (cmd[0] == 0x06u))
    {
        return true;
    }

    if((cmd[0] == CLRCELL[0]) && ((cmd[1] == CLRCELL[1]) ||
                                  (cmd[1] == CLRAUX[1]) ||
                                  (cmd[1] == CLRSPIN[1]) ||
                                  (cmd[1] == adbms6830_CLRFLAG[1]) ||
                                  (cmd[1] == CLRFC[1]) ||
                                  (cmd[1] == adbms6830_CLOVUV[1]) ||
                                  (cmd[1] == PLADC[1]) ||
                                  (cmd[1] == adbms6830_PLCADC[1]) ||
                                  (cmd[1] == adbms6830_PLSADC[1]) ||
                                  (cmd[1] == adbms6830_PLAUX1[1]) ||
                                  (cmd[1] == PLAUX2[1])))
    {
        return true;
    }

    return false;
}

static bool adbms6830_wr48_increments_counter(const uint8_t cmd[CMDSZ])
{
    if(cmd == NULL)
    {
        return false;
    }

    return ((cmd[0] == adbms6830_WRCFGA[0]) && (cmd[1] == adbms6830_WRCFGA[1])) ||
           ((cmd[0] == adbms6830_WRCFGB[0]) && (cmd[1] == adbms6830_WRCFGB[1])) ||
           ((cmd[0] == adbms6830_WRPWM1[0]) && (cmd[1] == adbms6830_WRPWM1[1])) ||
           ((cmd[0] == adbms6830_WRPWM2[0]) && (cmd[1] == adbms6830_WRPWM2[1])) ||
           ((cmd[0] == adbms6830_WRCOMM[0]) && (cmd[1] == adbms6830_WRCOMM[1])) ||
           ((cmd[0] == adbms6830_CLRFLAG[0]) && (cmd[1] == adbms6830_CLRFLAG[1])) ||
           ((cmd[0] == adbms6830_CLOVUV[0]) && (cmd[1] == adbms6830_CLOVUV[1]));
}

bool adbms6830_read_packet_pec_ok(const uint8_t *data)
{
    uint16_t received_pec;
    uint16_t calculated_pec;

    if(data == NULL)
    {
        return false;
    }

    received_pec = (uint16_t)(((data[RX_DATA - 2u] & 0x03u) << 8u) |
                              data[RX_DATA - 1u]);
    calculated_pec = pec10_calc(1, RX_DATA - 2u, (uint8_t *)data);
    return received_pec == calculated_pec;
}

bool adbms6830_read_packet_counter_ok(const adbms6830_driver_t *dev,
                                             uint8_t current_ic)
{
    if((dev == NULL) || (current_ic >= ADBMS6830_MAX_TRACKED_ICS))
    {
        return false;
    }

    return (dev->health.last_cmd_counter_mismatch_mask &
            (uint16_t)(1u << current_ic)) == 0u;
}

void adbms6830_spi_debug_enable(adbms6830_driver_t *dev, bool enable)
{
    if(dev == NULL)
    {
        return;
    }

    dev->spi_debug.enabled = enable;
}

void adbms6830_spi_debug_clear(adbms6830_driver_t *dev)
{
    bool was_enabled;

    if(dev == NULL)
    {
        return;
    }

    was_enabled = dev->spi_debug.enabled;
    memset(&dev->spi_debug, 0, sizeof(dev->spi_debug));
    /* WRCFGB history is a separate safety audit trail.  A routine SPI-counter
     * clear must not erase the evidence needed to identify a delayed shadow
     * mutation; the bounded ring is reset only by driver initialization. */
    dev->spi_debug.enabled = was_enabled;
    dev->spi_debug.last_status = HAL_OK;
    dev->spi_debug.last_tx_status = HAL_OK;
    dev->spi_debug.last_rx_status = HAL_OK;
    dev->spi_debug.last_xfer_status = HAL_OK;
}

const adbms6830_spi_debug_t *adbms6830_spi_debug_get(const adbms6830_driver_t *dev)
{
    return (dev == NULL) ? NULL : &dev->spi_debug;
}

const char *adbms6830_spi_op_str(adbms6830_spi_op_t op)
{
    switch(op)
    {
    case ADBMS6830_SPI_OP_NONE:   return "none";
    case ADBMS6830_SPI_OP_CMD:    return "cmd";
    case ADBMS6830_SPI_OP_WR48:   return "wr48";
    case ADBMS6830_SPI_OP_RD48:   return "rd48";
    case ADBMS6830_SPI_OP_STCOMM: return "stcomm";
    case ADBMS6830_SPI_OP_PROBE:  return "probe";
    case ADBMS6830_SPI_OP_WAKE:   return "wake";
    case ADBMS6830_SPI_OP_COLD_WAKE: return "cold_wake";
    case ADBMS6830_SPI_OP_READ_SID: return "read_sid";
    case ADBMS6830_SPI_OP_READ_STATUS: return "read_status";
    case ADBMS6830_SPI_OP_DIAGNOSTIC_REFRESH: return "diag_refresh";
    case ADBMS6830_SPI_OP_STARTUP_BASELINE: return "startup_baseline";
    case ADBMS6830_SPI_OP_CLEAR_FLAGS: return "clear_flags";
    case ADBMS6830_SPI_OP_CONFIG_CHECK: return "config_check";
    case ADBMS6830_SPI_OP_BALANCE_CHECK: return "balance_check";
    case ADBMS6830_SPI_OP_CELL_ADC_SELF_TEST: return "cell_adc_diag";
    case ADBMS6830_SPI_OP_CS_COMPARE: return "cs_compare";
    case ADBMS6830_SPI_OP_S_ADC_DUMP: return "s_adc_dump";
    case ADBMS6830_SPI_OP_C_ADC_DUMP: return "c_adc_dump";
    case ADBMS6830_SPI_OP_CONVERSION_TIMING: return "conv_timing";
    case ADBMS6830_SPI_OP_CONFIG_STRESS: return "config_stress";
    case ADBMS6830_SPI_OP_RECOVERY: return "recovery";
    case ADBMS6830_SPI_OP_RAW_DUMP: return "raw_dump";
    case ADBMS6830_SPI_OP_OPEN_WIRE_BASELINE: return "open_wire_baseline";
    case ADBMS6830_SPI_OP_OPEN_WIRE_EVEN: return "open_wire_even";
    case ADBMS6830_SPI_OP_OPEN_WIRE_ODD: return "open_wire_odd";
    case ADBMS6830_SPI_OP_OPEN_WIRE_FULL: return "open_wire_full";
    case ADBMS6830_SPI_OP_AUX_GPIO_DIAG: return "aux_gpio_diag";
    case ADBMS6830_SPI_OP_SCOPE: return "scope";
    default:                      return "unknown";
    }
}

static void adbms6830_spi_debug_note_tx(adbms6830_driver_t *dev,
                                        adbms6830_spi_op_t op,
                                        const uint8_t *cmd,
                                        const uint8_t *tx,
                                        uint16_t tx_len,
                                        uint16_t rx_len)
{
    uint16_t preview_len;

    if((dev == NULL) || (!dev->spi_debug.enabled))
    {
        return;
    }

    dev->spi_debug.last_op = op;
    dev->spi_debug.last_string = dev->string;
    dev->spi_debug.last_tx_len = tx_len;
    dev->spi_debug.last_rx_len = rx_len;
    dev->spi_debug.last_total_len =
        (rx_len > (uint16_t)(UINT16_MAX - tx_len)) ?
        UINT16_MAX : (uint16_t)(tx_len + rx_len);
    dev->spi_debug.last_read_pec_pass_mask = 0u;
    dev->spi_debug.last_read_pec_fail_mask = 0u;
    memset(dev->spi_debug.last_cmd_counter, 0, sizeof(dev->spi_debug.last_cmd_counter));
    memset(dev->spi_debug.last_tx_preview, 0, sizeof(dev->spi_debug.last_tx_preview));
    memset(dev->spi_debug.last_rx_preview, 0, sizeof(dev->spi_debug.last_rx_preview));

    if(cmd != NULL)
    {
        dev->spi_debug.last_cmd[0] = cmd[0];
        dev->spi_debug.last_cmd[1] = cmd[1];
    }
    else
    {
        dev->spi_debug.last_cmd[0] = 0u;
        dev->spi_debug.last_cmd[1] = 0u;
    }

    if((tx != NULL) && (tx_len > 0u))
    {
        preview_len = adbms6830_min_u16(tx_len, ADBMS6830_SPI_DEBUG_PREVIEW_BYTES);
        memcpy(dev->spi_debug.last_tx_preview, tx, preview_len);
    }
}

static void adbms6830_spi_debug_note_rx(adbms6830_driver_t *dev,
                                        const uint8_t *rx,
                                        uint16_t rx_len,
                                        HAL_StatusTypeDef status)
{
    uint16_t preview_len;

    if((dev == NULL) || (!dev->spi_debug.enabled))
    {
        return;
    }

    if((rx != NULL) && (rx_len > 0u))
    {
        preview_len = adbms6830_min_u16(rx_len, ADBMS6830_SPI_DEBUG_PREVIEW_BYTES);
        memcpy(dev->spi_debug.last_rx_preview, rx, preview_len);
    }

    dev->spi_debug.last_status = status;
    dev->spi_debug.last_xfer_status = status;
}

HAL_StatusTypeDef adbms6830_spi_probe_rdcfga(adbms6830_driver_t *dev)
{
    HAL_StatusTypeDef status;

    if(dev == NULL)
    {
        return HAL_ERROR;
    }

    adbms6830_spi_debug_enable(dev, true);

    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_PROBE;
    }

    status = adbms6830_rd48_checked(dev, adbms6830_RDCFGA, shared_buf);
    if((status == HAL_OK) && adbms6830_last_read_integrity_ok(dev))
    {
        adbms6830_parse_cfga(dev, shared_buf);
    }
    else if(status == HAL_OK)
    {
        status = HAL_ERROR;
    }

    return status;
}

HAL_StatusTypeDef adbms6830_spi_probe_rdcfga_on_string(adbms6830_driver_t *dev, adbms_string string)
{
    HAL_StatusTypeDef status;
    adbms_string previous;

    if((dev == NULL) || !adbms6830_string_valid(string))
    {
        return HAL_ERROR;
    }

    previous = dev->string;
    dev->string = string;
    status = adbms6830_spi_probe_rdcfga(dev);
    dev->string = previous;

    return status;
}

HAL_StatusTypeDef adbms6830_scope_activity(adbms6830_driver_t *dev,
                                           adbms_string string,
                                           adbms6830_scope_mode_t mode,
                                           uint16_t repeat_count)
{
    static uint8_t scope_pattern[] =
    {
        0xAAu, 0x55u, 0xFFu, 0x00u, 0x69u, 0x96u, 0x12u, 0x34u
    };
    HAL_StatusTypeDef status = HAL_OK;
    adbms_string previous;
    uint16_t repeat;

    if((dev == NULL) || !adbms6830_string_valid(string) || (repeat_count == 0u))
    {
        return HAL_ERROR;
    }

    repeat = (repeat_count > 100u) ? 100u : repeat_count;
    previous = dev->string;
    dev->string = string;
    adbms6830_spi_debug_enable(dev, true);

    for(uint16_t i = 0u; i < repeat; i++)
    {
        if(dev->spi_debug.enabled)
        {
            dev->spi_debug.last_op = ADBMS6830_SPI_OP_SCOPE;
        }

        switch(mode)
        {
        case ADBMS6830_SCOPE_WAKE:
            adbms6830_link_forget(dev); /* Explicit waveform request. */
            status = adbms6830_wakeup_checked(dev);
            break;
        case ADBMS6830_SCOPE_CMD:
            status = adbms6830_wakeup_checked(dev);
            if(status == HAL_OK)
            {
                status = adbms6830_cmd_checked(dev, adbms6830_RDCFGA);
            }
            if(dev->spi_debug.enabled)
            {
                dev->spi_debug.last_op = ADBMS6830_SPI_OP_SCOPE;
            }
            break;
        case ADBMS6830_SCOPE_READ:
            status = adbms6830_rd48_checked(dev, adbms6830_RDCFGA, shared_buf);
            if(dev->spi_debug.enabled)
            {
                dev->spi_debug.last_op = ADBMS6830_SPI_OP_SCOPE;
            }
            break;
        case ADBMS6830_SCOPE_PATTERN:
            status = adbms6830_spi_write(dev,
                                         scope_pattern,
                                         (uint16_t)sizeof(scope_pattern),
                                         1u);
            break;
        default:
            status = HAL_ERROR;
            break;
        }

        if(status != HAL_OK)
        {
            break;
        }

        status = adbms6830_wait_cooperative(dev, 2000u);
        if(status != HAL_OK)
        {
            break;
        }
    }

    dev->string = previous;
    return status;
}

static ams_spi6_board_port_t adbms6830_spi_port(const adbms6830_driver_t *dev, bool own_cs)
{
    ams_spi6_board_port_t port = {.handle = dev->hspi};
    if(own_cs && adbms6830_active_cs_valid(dev))
    {
        port.cs_port = dev->cs_port[dev->string];
        port.cs_pin = dev->cs_pin[dev->string];
    }
    return port;
}

static HAL_StatusTypeDef adbms6830_wake_train(adbms6830_driver_t *dev,
                                               bool cold)
{
    const uint16_t edge_us = cold ? WAKEUP_US_DELAY : AMS_ADBMS_WARM_WAKE_EDGE_US;
    HAL_StatusTypeDef status = HAL_OK;
    uint32_t edge_start_us = 0u, edge_start_ms = 0u;
    adbms_spi_lock();
    ams_spi6_board_port_t port = adbms6830_spi_port(dev, true);
    ams_spi_session_t bus = {.ops = ams_spi6_board_operations(), .context = &port};
    status = ams_spi6_to_hal(ams_spi_session_begin(&bus, AMS_SPI_NORMAL, true));
    if(status != HAL_OK)
    {
        adbms6830_link_forget(dev);
        adbms_spi_unlock();
        return status;
    }
    for(uint8_t i = 0u; i < dev->physical_chain_count; i++)
    {
        for(uint8_t edge = 0u; edge < 2u; edge++)
        {
            edge_start_us = adbms6830_runtime_time_us(dev);
            edge_start_ms = HAL_GetTick();
            status = ams_spi6_to_hal(ams_spi_session_set_cs(&bus, edge == 0u));
            if(status == HAL_OK) status = adbms6830_us_delay(dev, edge_us);
            /* Preemption must not stretch a train past minimum idle time.
             * Fail this attempt; never mask safety interrupts or loop forever. */
            if((status == HAL_OK) &&
               ((uint32_t)(adbms6830_runtime_time_us(dev) - edge_start_us) >=
                AMS_ADBMS_WAKE_EDGE_MAX_US))
            {
                adbms6830_increment_u32_sat(&dev->session.wake_gap_abort_count);
                status = HAL_BUSY;
            }
            if(status != HAL_OK) break;
        }
        if(status != HAL_OK) break;
    }
    status = ams_spi6_to_hal(ams_spi_session_end(&bus, ams_spi6_from_hal(status)));
    if(status == HAL_OK)
    {
        adbms6830_increment_u32_sat(&dev->session.full_wake_count);
        adbms6830_increment_u32_sat(cold ? &dev->session.cold_wake_count :
                                           &dev->session.warm_wake_count);
        adbms6830_session_note_activity(dev, edge_start_us, edge_start_ms);
    }
    else
    {
        adbms6830_link_forget(dev);
    }
    adbms_spi_unlock();
    return status;
}

HAL_StatusTypeDef adbms6830_wakeup_checked(adbms6830_driver_t* dev)
{
    if((dev == NULL) || !adbms6830_topology_valid(dev)) return HAL_ERROR;
    if(!adbms6830_link_matches(dev)) adbms6830_link_forget(dev);
#if AMS_ENABLE_ADBMS_AWAKE_SESSION
    uint32_t now_us = adbms6830_runtime_time_us(dev);
    uint32_t now_ms = HAL_GetTick();
    /* Zero is a valid timestamp, not a sentinel. */
    if(adbms6830_link_recent(dev, now_us, now_ms))
    {
        adbms6830_increment_u32_sat(&dev->session.skipped_wake_count);
        return HAL_OK;
    }
    if(dev->session.coherent_snapshot_active) return HAL_BUSY;
    bool warm = dev->wake.verified &&
                (dev->physical_chain_count == (uint8_t)dev->num_ics) &&
                ((uint32_t)(now_ms - dev->wake.verified_ms) <
                 AMS_ADBMS_CORE_PROOF_MAX_AGE_MS);
    if(!warm) adbms6830_link_forget(dev);
    return adbms6830_wake_train(dev, !warm);
#else
    return adbms6830_wake_train(dev, true);
#endif
}

void adbms6830_wakeup(adbms6830_driver_t* dev)
{
    (void)adbms6830_wakeup_checked(dev);
}

void adbms6830_wakeup_cold(adbms6830_driver_t* dev)
{
    if(!adbms6830_topology_valid(dev)) return;
    adbms6830_link_forget(dev);
    if(dev->spi_debug.enabled) dev->spi_debug.last_op = ADBMS6830_SPI_OP_COLD_WAKE;
    /* Explicit service/startup recovery always forces a real cold train. */
    if(adbms6830_wake_train(dev, true) != HAL_OK) return;
    (void)adbms6830_wait_cooperative(dev, 5000u);
}

/* Lower bound on the last physical clock, not a late completion timestamp.
 * SPI6 APB2 is bounded by 108 MHz on STM32F767. Floor division deliberately
 * underestimates wire duration. Preemption can only move the real end later.
 * Retain the original coarse ms age as an additional conservative wrap check. */
static uint32_t adbms6830_frame_activity_lower_bound(adbms6830_driver_t *dev,
    uint32_t start, uint16_t bytes)
{
    uint32_t wire_min_us = ams_spi6_frame_min_wire_us(dev->hspi, bytes);
    uint32_t observed = adbms6830_runtime_time_us(dev) - start;
    return observed >= wire_min_us ? start + wire_min_us : start;
}

/* Owner-only bounded binary ring, readable through SWD; no UART/ISR work.
 * end_us is software observation, NOT proof of last physical SCK activity. */
static void adbms6830_trace_frame(adbms6830_driver_t *dev, uint32_t start,
                                  HAL_StatusTypeDef status, uint16_t bytes, ams_spi_wire_t wire)
{
    uint32_t seq = dev->session.frame_trace_sequence;
    adbms6830_frame_trace_t *event = &dev->session.frame_trace[seq % 32u];
    event->start_us = start;
    event->end_us = adbms6830_runtime_time_us(dev);
    event->bytes = bytes;
    event->status = (uint8_t)status;
    event->coherent = dev->session.coherent_snapshot_active;
    dev->session.frame_trace_wire[seq % 32u] = (uint8_t)wire;
    dev->session.frame_trace_sequence = seq + 1u;
    if(dev->session.frame_trace_count < sizeof(dev->session.frame_trace) / sizeof(dev->session.frame_trace[0]))
        dev->session.frame_trace_count++;
}

static bool adbms6830_is_comm_frame(const uint8_t *data, uint16_t len)
{
    return len >= 2u && data[0] == 0x07u && data[1] == 0x23u;
}

HAL_StatusTypeDef adbms6830_spi_write_profile(adbms6830_driver_t *dev,
                                                    uint8_t *data,
                                                    uint16_t len,
                                                    uint8_t use_cs,
                                                    ams_spi_profile_t profile)
{
    HAL_StatusTypeDef status;

    if((dev == NULL) || (dev->hspi == NULL) || (data == NULL) || (len == 0u) ||
       (use_cs && !adbms6830_active_cs_valid(dev)))
    {
        return HAL_ERROR;
    }

    adbms_spi_lock();
    ams_spi6_board_port_t port = adbms6830_spi_port(dev, use_cs != 0u);
    ams_spi_session_t bus = {.ops = ams_spi6_board_operations(), .context = &port};
    status = ams_spi6_to_hal(ams_spi_session_begin(&bus, profile, use_cs != 0u));
    if(status != HAL_OK)
    {
        adbms6830_trace_frame(dev, adbms6830_runtime_time_us(dev), status, len, bus.result.wire);
        adbms6830_link_forget(dev);
        adbms_spi_unlock();
        return status;
    }
    if(len >= 2u && ((data[0] == adbms6830_WRCFGA[0] && data[1] == adbms6830_WRCFGA[1]) ||
                    (data[0] == adbms6830_SRST[0] && data[1] == adbms6830_SRST[1])))
        dev->wake.reference_known = false;
    adbms6830_spi_debug_note_tx(dev, dev->spi_debug.last_op, data, data, len, 0u);

    uint32_t frame_start_us = adbms6830_runtime_time_us(dev);
    uint32_t frame_start_ms = HAL_GetTick();
    ams_spi_status_t transfer_status =
        ams_spi_session_transfer(&bus, data, NULL, len, ams_spi6_frame_timeout_ms(dev->hspi, len));
    uint32_t activity_lower = adbms6830_frame_activity_lower_bound(dev, frame_start_us, len);
    status = ams_spi6_to_hal(ams_spi_session_end(&bus, transfer_status));
    adbms6830_trace_frame(dev, frame_start_us, status, len, bus.result.wire);

    if(status == HAL_OK)
    {
        adbms6830_session_note_activity(dev,
            activity_lower, frame_start_ms);
    }

    if(status != HAL_OK)
    {
        adbms6830_link_forget(dev);
        adbms6830_increment_u32_sat(&dev->health.spi_error_count);
    }

    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.tx_count++;
        dev->spi_debug.last_tx_status = status;
        dev->spi_debug.last_status = status;
        if(status != HAL_OK)
        {
            dev->spi_debug.error_count++;
        }
    }

    adbms_spi_unlock();
    return status;
}


HAL_StatusTypeDef adbms6830_spi_write(adbms6830_driver_t *dev,
                                     uint8_t *data, uint16_t len, uint8_t use_cs)
{
    /* Preserve the legacy raw service API. Production COMM selects its rate explicitly. */
    ams_spi_profile_t profile = data != NULL && adbms6830_is_comm_frame(data, len)
                                ? AMS_SPI_COMM : AMS_SPI_NORMAL;
    return adbms6830_spi_write_profile(dev, data, len, use_cs, profile);
}

void adbms6830_cmd(adbms6830_driver_t* dev, uint8_t cmd[CMDSZ])
{
    (void)adbms6830_cmd_checked(dev, cmd);
}

/* Recursive bus ownership covers the complete checked operation. */
static HAL_StatusTypeDef adbms6830_cmd_checked_owned(adbms6830_driver_t *dev, uint8_t cmd[CMDSZ]);
HAL_StatusTypeDef adbms6830_cmd_checked(adbms6830_driver_t *dev, uint8_t cmd[CMDSZ])
{
    adbms_spi_lock();
    HAL_StatusTypeDef result = adbms6830_cmd_checked_owned(dev, cmd);
    adbms_spi_unlock();
    return result;
}

static HAL_StatusTypeDef adbms6830_cmd_checked_owned(adbms6830_driver_t* dev, uint8_t cmd[CMDSZ])
{
    uint16_t pec15;
    HAL_StatusTypeDef status;

    if((dev == NULL) || (cmd == NULL) || !adbms6830_topology_valid(dev))
    {
        return HAL_ERROR;
    }

    status = dev->session.active ? adbms6830_session_require_awake(dev) :
                                   adbms6830_wakeup_checked(dev);
    if(status != HAL_OK) return status;

    write_buf[0] = cmd[0];
    /* An intervening AUX conversion or reset withdraws deferred ownership.
     * This includes service CLI conversions between scan epochs. */
    if(((cmd[0] & 0xFEu) == 0x04u) ||
       ((cmd[0] == adbms6830_SRST[0]) && (cmd[1] == adbms6830_SRST[1])))
    {
        dev->status_conversion_pending = false;
    }
    write_buf[1] = cmd[1];
    pec15 = Pec15_Calc(CMDSZ, cmd);
    write_buf[2] = (uint8_t)(pec15 >> 8);
    write_buf[3] = (uint8_t)(pec15);

    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_CMD;
    }

    status = adbms6830_spi_write(dev, write_buf, CMDSZ + PEC15SZ, 1);
    if(status == HAL_OK)
    {
        if(adbms6830_cmd_resets_counter(cmd))
        {
            adbms6830_note_counter_reset(dev);
        }
        else if(adbms6830_cmd_increments_counter(cmd))
        {
            adbms6830_note_counter_increment(dev);
        }
    }

    if((cmd[0] == adbms6830_SRST[0]) && (cmd[1] == adbms6830_SRST[1]))
    {
        adbms6830_link_forget(dev);
    }
    return status;
}

// Tx/Rx Utility
void adbms6830_wr48(adbms6830_driver_t* dev, uint8_t cmd[CMDSZ], uint8_t* tx_data)
{
    (void)adbms6830_wr48_checked(dev, cmd, tx_data);
}

/* Recursive bus ownership covers the complete checked operation. */
static HAL_StatusTypeDef adbms6830_wr48_checked_owned(adbms6830_driver_t *dev, uint8_t cmd[CMDSZ], uint8_t *tx_data);
HAL_StatusTypeDef adbms6830_wr48_checked(adbms6830_driver_t *dev, uint8_t cmd[CMDSZ], uint8_t *tx_data)
{
    adbms_spi_lock();
    HAL_StatusTypeDef result = adbms6830_wr48_checked_owned(dev, cmd, tx_data);
    adbms_spi_unlock();
    return result;
}

static HAL_StatusTypeDef adbms6830_wr48_checked_owned(adbms6830_driver_t* dev,
                                                uint8_t cmd[CMDSZ],
                                                uint8_t* tx_data)
{
    uint16_t pec15;
    uint16_t data_pec;
    uint16_t tx_sz;
    uint16_t cmd_index = 0;
    uint8_t src_addr = 0;
    uint8_t temp[TX_DATA];
    HAL_StatusTypeDef status;

    if(!adbms6830_topology_valid(dev) ||
       (dev->string != dev->write_string) ||
       (cmd == NULL) ||
       (tx_data == NULL))
    {
        return HAL_ERROR;
    }

    tx_sz = CMDSZ + PEC15SZ + ((TX_DATA + DPECSZ) * (uint16_t)dev->num_ics);
    if(tx_sz > BUFSZ)
    {
        return HAL_ERROR;
    }

    /* Writes may reuse a guarded transaction session, never a SNAP epoch. */
#if AMS_ENABLE_ADBMS_AWAKE_SESSION
    status = (dev->session.active && !dev->session.coherent_snapshot_active) ?
             adbms6830_session_require_awake(dev) : adbms6830_wakeup_checked(dev);
#else
    status = adbms6830_wakeup_checked(dev);
#endif
    if(status != HAL_OK)
    {
        return status;
    }

    /* 2. Prepare Command + PEC15 */
    write_buf[0] = cmd[0];
    write_buf[1] = cmd[1];
    pec15 = Pec15_Calc(CMDSZ, cmd);
    write_buf[2] = (uint8_t)(pec15 >> 8);
    write_buf[3] = (uint8_t)pec15;
    cmd_index = 4;

    /* 3. Pack Data + PEC10 in reverse order for daisy chain */
    for (uint8_t current_ic = (uint8_t)dev->num_ics; current_ic > 0u; current_ic--)
    {
        src_addr = (uint8_t)((current_ic - 1u) * TX_DATA);

        for (uint8_t current_byte = 0u; current_byte < TX_DATA; current_byte++)
        {
            write_buf[cmd_index] = tx_data[src_addr + current_byte];
            temp[current_byte] = tx_data[src_addr + current_byte];
            cmd_index++;
        }

        data_pec = pec10_calc(0, TX_DATA, temp);
        write_buf[cmd_index] = (uint8_t)(data_pec >> 8);
        cmd_index++;
        write_buf[cmd_index] = (uint8_t)data_pec;
        cmd_index++;
    }

    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_WR48;
    }

    status = adbms6830_spi_write(dev, write_buf, tx_sz, 1);
    if((status == HAL_OK) && adbms6830_wr48_increments_counter(cmd))
    {
        adbms6830_note_counter_increment(dev);
    }

    return status;
}


void adbms6830_rd48(adbms6830_driver_t* dev, uint8_t cmd[CMDSZ], uint8_t* rx_data)
{
    (void)adbms6830_rd48_checked(dev, cmd, rx_data);
}

/* Recursive bus ownership covers the complete checked operation. */
static HAL_StatusTypeDef adbms6830_rd48_checked_owned(adbms6830_driver_t *dev, uint8_t cmd[CMDSZ], uint8_t *rx_data);
/* Guarded by the SPI lock. */
static bool rd48_first_try;
#ifndef RD48_ATTEMPTS
#define RD48_ATTEMPTS (AMS_TEST_RELAXED ? 5u : 3u)
#endif

HAL_StatusTypeDef adbms6830_rd48_checked(adbms6830_driver_t *dev, uint8_t cmd[CMDSZ], uint8_t *rx_data)
{
    adbms_spi_lock();
    HAL_StatusTypeDef result = HAL_ERROR;
    uint8_t kept[RX_DATA * ADBMS6830_MAX_TRACKED_ICS];
    uint16_t good = 0u;
    const uint16_t all = (dev != NULL) ? (uint16_t)((1u << dev->num_ics) - 1u) : 0u;
    /* Registers do not change by being read. Keep each chip's first good reply
     * and read again for the chips that are still missing. A missed command is
     * never retried away. The error counters keep every attempt. */
    for(uint8_t attempt = 0u; attempt < RD48_ATTEMPTS; attempt++)
    {
        rd48_first_try = (attempt + 1u) < RD48_ATTEMPTS;
        result = adbms6830_rd48_checked_owned(dev, cmd, rx_data);
        rd48_first_try = false;
        if((result != HAL_OK) || (dev == NULL)) break;
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            const uint16_t bit = (uint16_t)(1u << ic);
            if(((dev->health.last_pec_pass_mask & bit) != 0u) && ((good & bit) == 0u))
            {
                memcpy(&kept[ic * RX_DATA], &rx_data[ic * RX_DATA], RX_DATA);
                good |= bit;
            }
        }
        if((dev->health.last_cmd_counter_mismatch_mask != 0u) || (good == all)) break;
    }
    if((result == HAL_OK) && (dev != NULL) && (good == all) && (all != 0u) &&
       (dev->health.last_cmd_counter_mismatch_mask == 0u))
    {
        memcpy(rx_data, kept, (size_t)RX_DATA * dev->num_ics);
        dev->health.last_pec_pass_mask = all;
        dev->health.last_pec_fail_mask = 0u;
    }
#if AMS_TEST_RELAXED
    else if((result == HAL_OK) && (dev != NULL) &&
            (dev->health.last_cmd_counter_mismatch_mask == 0u))
    {
        /* Still an error, but the chips that did answer can be used. */
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            if((good & (1u << ic)) != 0u)
                memcpy(&rx_data[ic * RX_DATA], &kept[ic * RX_DATA], RX_DATA);
        }
        dev->health.last_pec_pass_mask = good;
        dev->health.last_pec_fail_mask = (uint16_t)(all & (uint16_t)~good);
    }
#endif
    adbms_spi_unlock();
    return result;
}

static HAL_StatusTypeDef adbms6830_rd48_checked_owned(adbms6830_driver_t* dev,
                                                uint8_t cmd[CMDSZ],
                                                uint8_t* rx_data)
{
    uint16_t pec15;
    uint16_t received_pec;
    uint16_t calculated_pec;
    uint16_t rx_sz;
    uint8_t wrcmd[CMDSZ + PEC15SZ] = {0};
    HAL_StatusTypeDef status;

    if(!adbms6830_topology_valid(dev) || (cmd == NULL) || (rx_data == NULL))
    {
        return HAL_ERROR;
    }

    rx_sz = RX_DATA * (uint16_t)dev->num_ics;
    if(rx_sz > BUFSZ)
    {
        return HAL_ERROR;
    }

    /* 1. Prepare Command + PEC15 */
    wrcmd[0] = cmd[0];
    wrcmd[1] = cmd[1];
    pec15 = Pec15_Calc(CMDSZ, cmd);
    wrcmd[2] = (uint8_t)(pec15 >> 8);
    wrcmd[3] = (uint8_t)pec15;

    dev->health.last_pec_pass_mask = 0u;
    dev->health.last_pec_fail_mask = 0u;
    dev->health.last_cmd_counter_mismatch_mask = 0u;
    dev->health.unexpected_counter_reset_mask = 0u;

    /* 2. Standalone reads retain the conservative checked wake.  A bounded
     * awake session may skip it only while the session-age guard is valid. */
#if AMS_ENABLE_ADBMS_AWAKE_SESSION
    status = dev->session.active ?
             adbms6830_session_require_awake(dev) :
             adbms6830_wakeup_checked(dev);
#else
    status = adbms6830_wakeup_checked(dev);
#endif
    if(status != HAL_OK)
    {
        return status;
    }

    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_RD48;
    }

    /* 3. Send Command and Read Data with one CS-low full-duplex transfer. */
    status = adbms6830_spi_write_read(dev, wrcmd, CMDSZ + PEC15SZ, rx_data, rx_sz, 1);
    if(status != HAL_OK)
    {
        return status;
    }

    /* 4. Parse, Check PEC10, and Extract Command Counter */
    for (uint8_t current_ic = 0u; current_ic < (uint8_t)dev->num_ics; current_ic++)
    {
        uint16_t ic_base_idx = (uint16_t)current_ic * RX_DATA;
        uint8_t* ic_data = &rx_data[ic_base_idx];

        uint8_t cmd_counter = (uint8_t)(ic_data[RX_DATA - 2u] >> 2u);
        received_pec = (uint16_t)(((ic_data[RX_DATA - 2u] & 0x03u) << 8u) | ic_data[RX_DATA - 1u]);
        calculated_pec = pec10_calc(1, RX_DATA - 2u, ic_data);

        if(dev->spi_debug.enabled && (current_ic < ADBMS6830_MAX_TRACKED_ICS))
        {
            dev->spi_debug.last_cmd_counter[current_ic] = cmd_counter;
        }

        if (received_pec != calculated_pec)
        {
            adbms6830_note_pec_result(dev, current_ic, false);
            if(dev->spi_debug.enabled)
            {
                dev->spi_debug.last_read_pec_fail_mask |= (uint16_t)(1u << current_ic);
                dev->spi_debug.error_count++;
            }
        }
        else
        {
            adbms6830_note_pec_result(dev, current_ic, true);
            if(dev->spi_debug.enabled)
            {
                dev->spi_debug.last_read_pec_pass_mask |= (uint16_t)(1u << current_ic);
            }
        }

        /* Command-counter validation is a transport-integrity check, not a
         * diagnostic-logging feature.  Keep tracking it even when verbose SPI
         * capture is disabled from the service CLI. */
        adbms6830_note_observed_counter(dev,
                                        current_ic,
                                        cmd_counter,
                                        received_pec == calculated_pec);
    }

    if(adbms6830_last_read_integrity_ok(dev))
    {
        bool ref_live = adbms6830_reference_live(dev);
        dev->wake.reference_known = ref_live;
        if(cmd[0] == adbms6830_RDCFGA[0] && cmd[1] == adbms6830_RDCFGA[1])
        {
            bool refon = true, no_soak = true;
            for(uint8_t ic=0; ic<(uint8_t)dev->num_ics; ic++)
            {
                refon &= (rx_data[ic*RX_DATA] & 0x80u) != 0u;
                no_soak &= (rx_data[ic*RX_DATA+2u] & 0x80u) == 0u;
            }
            dev->wake.reference_known = refon;
            dev->wake.aux_no_soak = no_soak;
            if(refon && !ref_live)
                dev->wake.reference_observed_us = adbms6830_runtime_time_us(dev);
        }
        if(dev->wake.reference_known)
            dev->wake.reference_keepalive_ms = dev->wake.activity_ms;
        dev->wake.verified = true;
        dev->wake.verified_ms = dev->wake.activity_ms;
    }
    else if((!rd48_first_try && /* a part of the chain answers: the link is awake */
             !(AMS_TEST_RELAXED && (dev->health.last_pec_pass_mask != 0u))) ||
            (dev->health.last_cmd_counter_mismatch_mask != 0u))
    {
        adbms6830_link_forget(dev);
    }
    return HAL_OK;
}

// SPI communication
void adbms6830_set_cs(adbms6830_driver_t* dev, uint8_t state)
{
    if(!adbms6830_active_cs_valid(dev))
    {
        return;
    }

    (void)ams_spi6_chip_select(dev->hspi, dev->cs_port[dev->string],
                             dev->cs_pin[dev->string], (GPIO_PinState)state);
}


/* Verify once after invalidation; otherwise no SPI and no wait in steady state.
 * Reading REFON is proof of assertion, not proof that startup has completed.
 * Start the conservative 4.5 ms maturity interval at that observation. */
HAL_StatusTypeDef adbms6830_prepare_reference(adbms6830_driver_t *dev)
{
    HAL_StatusTypeDef status = HAL_OK;
    uint8_t config[RX_DATA * ADBMS6830_MAX_TRACKED_ICS];
    if(!adbms6830_topology_valid(dev)) return HAL_ERROR;
    adbms_spi_lock();
    if(!adbms6830_reference_live(dev))
    {
        adbms6830_increment_u32_sat(&dev->session.reference_probe_count);
        dev->wake.reference_known = false;
        status = adbms6830_rd48_checked(dev, adbms6830_RDCFGA, config);
        if(status == HAL_OK && (!adbms6830_last_read_integrity_ok(dev) ||
                               !adbms6830_reference_live(dev))) status = HAL_ERROR;
#if AMS_TEST_RELAXED
        if((status == HAL_ERROR) && (dev->health.last_pec_pass_mask != 0u) &&
           (dev->health.last_pec_fail_mask != 0u) &&
           (dev->health.last_cmd_counter_mismatch_mask == 0u))
        {
            /* Part of the chain answers: enough if those references are on. */
            bool refon = true;
            for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
            {
                refon = refon && (((dev->health.last_pec_pass_mask & (1u << ic)) == 0u) ||
                                  ((config[ic * RX_DATA] & 0x80u) != 0u));
            }
            status = refon ? adbms6830_wait_cooperative(dev,
                ADBMS6830_REFERENCE_PRECONVERSION_WAIT_US) : HAL_ERROR;
            adbms_spi_unlock();
            return status;
        }
#endif
    }
    if(status == HAL_OK)
    {
        uint32_t age = adbms6830_runtime_time_us(dev)-dev->wake.reference_observed_us;
        if(age < ADBMS6830_REFERENCE_PRECONVERSION_WAIT_US)
        {
            adbms6830_increment_u32_sat(&dev->session.reference_wait_count);
            status = adbms6830_wait_cooperative(dev,
                ADBMS6830_REFERENCE_PRECONVERSION_WAIT_US-age);
        }
        else adbms6830_increment_u32_sat(&dev->session.reference_reuse_count);
        if(status == HAL_OK && !adbms6830_reference_live(dev)) status = HAL_BUSY;
    }
    adbms_spi_unlock();
    return status;
}

HAL_StatusTypeDef adbms6830_spi_write_read(adbms6830_driver_t *dev,
                                           uint8_t* tx_Data,
                                           uint8_t tx_len,
                                           uint8_t* rx_data,
                                           uint16_t rx_len,
                                           uint8_t use_cs)
{
    HAL_StatusTypeDef status;
    uint16_t total_len;

    if((dev == NULL) || (dev->hspi == NULL) || (tx_Data == NULL) ||
       (rx_data == NULL) || (tx_len == 0u) || (rx_len == 0u) ||
       (use_cs && !adbms6830_active_cs_valid(dev)))
    {
        return HAL_ERROR;
    }

    if((rx_len > BUFSZ) ||
       (((uint32_t)tx_len + (uint32_t)rx_len) > BUFSZ))
    {
        return HAL_ERROR;
    }
    total_len = (uint16_t)((uint16_t)tx_len + rx_len);

    ams_spi_profile_t profile = adbms6830_is_comm_frame(tx_Data, tx_len) ? AMS_SPI_COMM : AMS_SPI_NORMAL;
    adbms_spi_lock();
    ams_spi6_board_port_t port = adbms6830_spi_port(dev, use_cs != 0u);
    ams_spi_session_t bus = {.ops = ams_spi6_board_operations(), .context = &port};
    status = ams_spi6_to_hal(ams_spi_session_begin(&bus, profile, use_cs != 0u));
    if(status != HAL_OK)
    {
        adbms6830_trace_frame(dev, adbms6830_runtime_time_us(dev), status, total_len, bus.result.wire);
        adbms6830_link_forget(dev);
        adbms_spi_unlock();
        return status;
    }
    if(tx_len >= 2u && ((tx_Data[0] == adbms6830_WRCFGA[0] && tx_Data[1] == adbms6830_WRCFGA[1]) ||
                       (tx_Data[0] == adbms6830_SRST[0] && tx_Data[1] == adbms6830_SRST[1])))
        dev->wake.reference_known = false;
    memset(spi_txrx_tx_buf, ADBMS6830_SPI_DUMMY_BYTE, total_len);
    memset(spi_txrx_rx_buf, 0, total_len);
    memcpy(spi_txrx_tx_buf, tx_Data, tx_len);

    adbms6830_spi_debug_note_tx(dev, dev->spi_debug.last_op, tx_Data, spi_txrx_tx_buf, tx_len, rx_len);

    uint32_t frame_start_us = adbms6830_runtime_time_us(dev);
    uint32_t frame_start_ms = HAL_GetTick();
    ams_spi_status_t transfer_status = ams_spi_session_transfer(&bus, spi_txrx_tx_buf,
        spi_txrx_rx_buf, total_len, ams_spi6_frame_timeout_ms(dev->hspi, total_len));
    uint32_t activity_lower = adbms6830_frame_activity_lower_bound(dev, frame_start_us, total_len);
    status = ams_spi6_to_hal(ams_spi_session_end(&bus, transfer_status));
    adbms6830_trace_frame(dev, frame_start_us, status, total_len, bus.result.wire);

    if(status == HAL_OK)
    {
        memcpy(rx_data, &spi_txrx_rx_buf[tx_len], rx_len);
        adbms6830_session_note_activity(dev,
            activity_lower, frame_start_ms);
    }
    else
    {
        memset(rx_data, 0, rx_len);
    }

    if(status != HAL_OK)
    {
        adbms6830_link_forget(dev);
        adbms6830_increment_u32_sat(&dev->health.spi_error_count);
    }

    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.tx_count++;
        dev->spi_debug.rx_count++;
        dev->spi_debug.last_tx_status = status;
        dev->spi_debug.last_rx_status = status;
        dev->spi_debug.last_xfer_status = status;
        dev->spi_debug.last_status = status;
        if(status != HAL_OK)
        {
            dev->spi_debug.error_count++;
        }
    }

    adbms6830_spi_debug_note_rx(dev, rx_data, rx_len, status);

    adbms_spi_unlock();
    return status;
}

void adbms6830_bind_runtime_hooks(adbms6830_driver_t *dev,
                                  adbms6830_cooperative_wait_fn_t wait_fn,
                                  adbms6830_time_us_fn_t time_fn,
                                  void *ctx)
{
    if(dev == NULL)
    {
        return;
    }
    adbms6830_link_forget(dev);
    dev->cooperative_wait_fn = wait_fn;
    dev->time_us_fn = time_fn;
    dev->runtime_hook_ctx = ctx;
}

const adbms6830_session_health_t *adbms6830_session_health_get(const adbms6830_driver_t *dev)
{
    return (dev != NULL) ? &dev->session : NULL;
}

HAL_StatusTypeDef adbms6830_session_inject_gap_once(adbms6830_driver_t *dev,
                                                       uint32_t gap_us,
                                                       bool bypass_guard)
{
#if AMS_ENABLE_SERVICE_CLI
    if((dev == NULL) || (gap_us == 0u) || (gap_us > 100000u))
    {
        return HAL_ERROR;
    }
    dev->session.inject_gap_us_once = gap_us;
    dev->session.inject_bypass_guard_once = bypass_guard;
    return HAL_OK;
#else
    (void)dev;
    (void)gap_us;
    (void)bypass_guard;
    return HAL_ERROR;
#endif
}

void adbms6830_session_begin_scan(adbms6830_driver_t *dev)
{
    if(dev != NULL)
    {
        dev->session.wake_count_scan_start = dev->session.full_wake_count;
    }
}

void adbms6830_session_end_scan(adbms6830_driver_t *dev)
{
    if(dev != NULL)
    {
        dev->session.wake_count_last_scan =
            dev->session.full_wake_count - dev->session.wake_count_scan_start;
    }
}

HAL_StatusTypeDef adbms6830_wait_cooperative(adbms6830_driver_t *dev, uint32_t microseconds)
{
    if(dev == NULL)
    {
        return HAL_ERROR;
    }
    if(microseconds == 0u)
    {
        return HAL_OK;
    }

    if((microseconds >= AMS_ADBMS_COOPERATIVE_WAIT_MIN_US) &&
       (dev->cooperative_wait_fn != NULL))
    {
        HAL_StatusTypeDef status;
        if(dev->session.long_wait_count != UINT32_MAX)
        {
            dev->session.long_wait_count++;
        }
        if(UINT64_MAX - dev->session.long_wait_requested_us >= microseconds)
        {
            dev->session.long_wait_requested_us += microseconds;
        }
        status = dev->cooperative_wait_fn(dev->runtime_hook_ctx, microseconds);
        if((status == HAL_BUSY) &&
           (dev->session.long_wait_interrupted_count != UINT32_MAX))
        {
            dev->session.long_wait_interrupted_count++;
        }
        return status;
    }

    if(microseconds > UINT16_MAX)
    {
        return HAL_ERROR;
    }
    /* Before the scheduler starts, TIM1 can complete this delay while the
     * interrupt-driven HAL tick does not advance. A conversion-length wait
     * expires the isoSPI link even when the cached timestamps look recent. */
    if(microseconds >= AMS_ADBMS_SESSION_GUARD_US)
    {
        dev->wake.activity_valid = false;
    }
    return adbms6830_us_delay(dev, (uint16_t)microseconds);
}

HAL_StatusTypeDef adbms6830_us_delay(adbms6830_driver_t* dev, uint16_t microseconds)
{
	uint32_t spins = 0u;
	uint32_t spin_budget;

	if(dev == NULL)
	{
		return HAL_ERROR;
	}
	if((dev->htim == NULL) || (dev->htim->Instance == NULL))
	{
		dev->delay_last_status = HAL_ERROR;
		return HAL_ERROR;
	}
	if(microseconds == 0u)
	{
		dev->delay_last_status = HAL_OK;
		return HAL_OK;
	}

	spin_budget = ADBMS6830_DELAY_BASE_SPINS +
	              ((uint32_t)microseconds * ADBMS6830_DELAY_SPINS_PER_US);
	__HAL_TIM_SET_COUNTER(dev->htim, 0);
	while(__HAL_TIM_GET_COUNTER(dev->htim) < microseconds)
	{
		if(spins++ >= spin_budget)
		{
			dev->delay_last_status = HAL_TIMEOUT;
			if(dev->delay_timeout_count != UINT32_MAX)
			{
				dev->delay_timeout_count++;
			}
			return HAL_TIMEOUT;
		}
	}
	dev->delay_last_status = HAL_OK;
	return HAL_OK;
}

/* Send one polling command and keep CS asserted while clocking status bits.
 * In a daisy chain, the status is valid after at least 2*N clocks and remains
 * low while any device is busy. The final received bit is sampled after every
 * full byte, which is safely beyond the required propagation clocks. */
HAL_StatusTypeDef adbms6830_poll_conversion_checked(
    adbms6830_driver_t *dev,
    const uint8_t poll_cmd[CMDSZ],
    uint32_t timeout_us,
    uint32_t *elapsed_us,
    uint32_t *clock_bytes,
    bool *observed_busy,
    bool *complete)
{
    uint8_t cmd_frame[CMDSZ + PEC15SZ];
    uint8_t tx = 0xFFu;
    uint8_t rx = 0u;
    uint16_t pec15;
    uint32_t bytes = 0u;
    uint32_t minimum_bits;
    uint32_t spins = 0u;
    uint32_t spin_budget;
    bool saw_busy = false;
    bool ready_in_time = false;
    HAL_StatusTypeDef status;

    if(elapsed_us != NULL)
    {
        *elapsed_us = 0u;
    }
    if(clock_bytes != NULL)
    {
        *clock_bytes = 0u;
    }
    if(complete != NULL)
    {
        *complete = false;
    }
    if(observed_busy != NULL)
    {
        *observed_busy = false;
    }

    if(!adbms6830_topology_valid(dev) || (poll_cmd == NULL) ||
       (dev->htim == NULL) || (dev->htim->Instance == NULL) ||
       (timeout_us == 0u) || (timeout_us > ADBMS6830_CONVERSION_POLL_TIMEOUT_US))
    {
        return HAL_ERROR;
    }

    /* The caller has already woken the chain and started the conversion.
     * Do not insert another wake delay here: it would distort the measured
     * conversion time and could allow a short conversion to complete before
     * polling begins. */
    cmd_frame[0] = poll_cmd[0];
    cmd_frame[1] = poll_cmd[1];
    pec15 = Pec15_Calc(CMDSZ, (uint8_t *)poll_cmd);
    cmd_frame[2] = (uint8_t)(pec15 >> 8u);
    cmd_frame[3] = (uint8_t)pec15;

    minimum_bits = 2u * (uint32_t)dev->physical_chain_count;
    spin_budget = ADBMS6830_POLL_SPIN_MARGIN +
                  (timeout_us * ADBMS6830_DELAY_SPINS_PER_US);

    uint32_t command_timeout_ms = ams_spi6_frame_timeout_ms(dev->hspi, sizeof(cmd_frame));
    uint32_t sample_timeout_ms = ams_spi6_frame_timeout_ms(dev->hspi, 1u);
    /* Reserve one HAL tick for timeout granularity and CS cleanup. The
     * conversion window itself remains measured from the end of the command. */
    const ams_spi_deadline_t deadline = {
        .now_us = adbms6830_spi_time_us, .context = dev,
        .start_us = adbms6830_runtime_time_us(dev),
        .budget_us = timeout_us + (command_timeout_ms + sample_timeout_ms + 1u) * 1000u,
        .cleanup_reserve_us = 1000u
    };
    ams_spi6_board_port_t port = adbms6830_spi_port(dev, true);
    ams_spi_session_t bus = {
        .ops = ams_spi6_board_operations(), .context = &port, .deadline = &deadline
    };
    uint32_t lock_budget_ms = ams_spi_session_budget_ms(&bus, UINT32_MAX);
    /* Keep one millisecond available to start the command after admission. */
    if(lock_budget_ms == 0u || !adbms_spi_service_try_lock(lock_budget_ms - 1u))
        return HAL_TIMEOUT;
    ams_spi_status_t begin = ams_spi_session_begin(&bus, AMS_SPI_NORMAL, true);
    if(begin != AMS_SPI_OK)
    {
        adbms_spi_unlock();
        return ams_spi6_to_hal(begin);
    }
    status = ams_spi6_to_hal(ams_spi_session_transfer(&bus, cmd_frame, NULL,
                             sizeof(cmd_frame), command_timeout_ms));
    if(bus.result.wire == AMS_SPI_WIRE_COMPLETE) adbms6830_note_counter_increment(dev);
    if(status == HAL_OK)
    {
        uint32_t poll_start_us = adbms6830_runtime_time_us(dev);
        __HAL_TIM_SET_COUNTER(dev->htim, 0u);

        while(__HAL_TIM_GET_COUNTER(dev->htim) < timeout_us &&
              adbms6830_runtime_time_us(dev) - poll_start_us < timeout_us)
        {
            status = ams_spi6_to_hal(ams_spi_session_transfer(&bus, &tx, &rx, 1u,
                                      sample_timeout_ms));
            if(status != HAL_OK) break;

            bytes++;
            if(__HAL_TIM_GET_COUNTER(dev->htim) >= timeout_us ||
               adbms6830_runtime_time_us(dev) - poll_start_us >= timeout_us)
                break;
            if((bytes * 8u) >= minimum_bits)
            {
                bool ready = (rx & 0x01u) != 0u;
                if(!ready) saw_busy = true;
                else if(saw_busy)
                {
                    ready_in_time = true;
                    break;
                }
            }

            if(spins++ >= spin_budget)
            {
                status = HAL_TIMEOUT;
                break;
            }
        }

        if(status == HAL_OK && !ready_in_time) status = HAL_TIMEOUT;
    }
    status = ams_spi6_to_hal(ams_spi_session_end(&bus, ams_spi6_from_hal(status)));
    adbms_spi_unlock();

    if(observed_busy != NULL) *observed_busy = saw_busy;
    if(complete != NULL) *complete = status == HAL_OK && ready_in_time;
    if(elapsed_us != NULL)
    {
        *elapsed_us = __HAL_TIM_GET_COUNTER(dev->htim);
    }
    if(clock_bytes != NULL)
    {
        *clock_bytes = bytes;
    }

    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.tx_count++;
        dev->spi_debug.rx_count += bytes;
        dev->spi_debug.last_tx_status = status;
        dev->spi_debug.last_rx_status = status;
        dev->spi_debug.last_xfer_status = status;
        dev->spi_debug.last_status = status;
        dev->spi_debug.last_cmd[0] = poll_cmd[0];
        dev->spi_debug.last_cmd[1] = poll_cmd[1];
        if(status != HAL_OK)
        {
            dev->spi_debug.error_count++;
        }
    }

    return status;
}
