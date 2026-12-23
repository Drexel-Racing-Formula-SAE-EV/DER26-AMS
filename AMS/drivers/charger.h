/*
 * charger.h
 *
 *  Created on: Jun 9, 2026
 *      Author: Mahad Faisal* (current implementation, 2026)
 *      First version by: Logan Sauerwald
 */

#ifndef INC_EXT_DRIVERS_CHARGER_H_
#define INC_EXT_DRIVERS_CHARGER_H_

#ifndef __CHARGER_H_
#define __CHARGER_H_

#include <stdbool.h>
#include <stdint.h>
#include "drivers/can/canbus.h"

#define CCS_CANBUS_ID      0x1806E5F4
#define CHARGER_RX_ID      0x18FF50E5u
/* 4.160 V/group, exact decivolt wire encoding. */
#include "config/ams_pack_config.h"
#define CHARGE_MAX_VOLTAGE_DECIV (AMS_PACK_SERIES_CELLS * 4160u / 100u)
#define CHARGE_MAX_CURRENT_DECIA 100u
#define CHARGE_MAX_VOLTAGE ((float)CHARGE_MAX_VOLTAGE_DECIV / 10.0f)
#define CHARGE_MAX_CURRENT ((float)CHARGE_MAX_CURRENT_DECIA / 10.0f)
#if CHARGE_MAX_VOLTAGE_DECIV != 2496u
#error "Incorrect 60S charger target"
#endif
#define CHARGER_COMMAND_PERIOD_MS 1000u
#define CHARGER_RX_TIMEOUT_MS     5000u
#define CHARGER_SERVICE_POWER_TIMEOUT_MS 60000u
#define CHARGER_CMD_ENABLE        0u
#define CHARGER_CMD_DISABLE       1u
/* A successful HAL queue operation is not an end-to-end charger
 * acknowledgement.  Repeat a zero-demand disable command on mode exit to
 * reduce the chance that one lost/arbitrated frame leaves the charger active. */
#define CHARGER_EXIT_DISABLE_FRAMES 3u

#if (CHARGER_EXIT_DISABLE_FRAMES < 1u) || (CHARGER_EXIT_DISABLE_FRAMES > 255u)
#error "CHARGER_EXIT_DISABLE_FRAMES must fit the nonzero uint8_t retry field"
#endif

typedef enum {
    CHARGER_DISABLE_REASON_NONE = 0u,
    CHARGER_DISABLE_REASON_HW_FAULT = (1u << 0),
    CHARGER_DISABLE_REASON_HARD_FAULT = (1u << 1),
    CHARGER_DISABLE_REASON_VOLTAGE_FAULT = (1u << 2),
    CHARGER_DISABLE_REASON_VOLTAGE_CHARGE_STOP = (1u << 3),
    CHARGER_DISABLE_REASON_VOLTAGE_INVALID = (1u << 4),
    CHARGER_DISABLE_REASON_TEMP_CHARGE_STOP = (1u << 5),
    CHARGER_DISABLE_REASON_TEMP_FAULT = (1u << 6),
    CHARGER_DISABLE_REASON_CURRENT_FAULT = (1u << 7),
    CHARGER_DISABLE_REASON_CURRENT_INVALID = (1u << 8),
    CHARGER_DISABLE_REASON_BMS_NOT_OK = (1u << 9),
    CHARGER_DISABLE_REASON_TX_FAIL = (1u << 10),
    CHARGER_DISABLE_REASON_STATE_EXIT = (1u << 11),
    CHARGER_DISABLE_REASON_OPERATOR = (1u << 12)
} charger_disable_reason_t;

typedef struct
{
    uint32_t tick;
    uint32_t controller_epoch;
    uint16_t voltage_deciv;
    uint16_t current_decia;
    uint8_t command;
    bool valid;
} charger_mailbox_sample_t;

typedef struct {
    canbus_device_t *canbus;
    float target_voltage;
    float target_current;
    float read_voltage;
    float read_current;
    uint8_t flags;
    bool hardware_fail;
    bool overtemp_fail;
    bool input_volt_fail;
    bool voltage_sense_fail; /* bit 3: starting/battery-detection inhibit; legacy name */
    bool remote_communication_fail; /* bit 4: charger reports command timeout */
    bool communication_fail; /* local receive timeout */
    bool charge_ready_seen; /* valid ready status received in this charge session */
    /* CAN TX completion runs in ISR context. These scalar status/identity
     * fields are therefore explicitly volatile for ISR/task visibility.
     * Compound shutdown-request invariants are protected by the task critical
     * section that owns state transitions plus the CAN mailbox ISR critical
     * section and request_id identity checks. */
    volatile bool tx_fail;
    volatile bool shutdown_pending;
    volatile uint8_t shutdown_frames_remaining;
    volatile HAL_StatusTypeDef last_tx_status;
    volatile HAL_StatusTypeDef last_shutdown_status;
    uint16_t disable_reason_mask;
    uint32_t last_rx_tick;
    volatile uint32_t tx_count;
    uint32_t rx_count;
    uint32_t tx_fail_count;
    volatile uint32_t shutdown_request_count;
    volatile uint32_t shutdown_tx_count;
    uint32_t shutdown_tx_fail_count;
    charger_mailbox_sample_t mailbox_sample;
} charger_t;

/* Until the installed charger's startup sequencing is verified, keep bit 3
 * as an inhibit. BMS_OK is not proof of closed contactors. */
static inline bool charger_status_inhibit(const charger_t *ccs)
{
    return ccs->hardware_fail || ccs->overtemp_fail || ccs->input_volt_fail ||
           ccs->voltage_sense_fail || ccs->remote_communication_fail ||
           ccs->communication_fail || ccs->tx_fail;
}

static inline bool charger_rx_fresh(const charger_t *ccs, uint32_t now)
{
    return ccs->last_rx_tick != 0u &&
           (uint32_t)(now - ccs->last_rx_tick) <= CHARGER_RX_TIMEOUT_MS;
}

/* Pack-safe AIR startup can precede the first ready status. Once ready has
 * been seen, losing charger status must drop hardware permission as before. */
static inline bool charger_charge_air_inhibit(const charger_t *ccs, uint32_t now)
{
    if(ccs->charge_ready_seen)
    {
        return ccs->shutdown_pending || !charger_rx_fresh(ccs, now) ||
               charger_status_inhibit(ccs);
    }

    return ccs->hardware_fail || ccs->overtemp_fail || ccs->input_volt_fail ||
           ccs->remote_communication_fail || ccs->tx_fail || ccs->shutdown_pending;
}

void charger_init(charger_t *dev, canbus_device_t *canbus);

#endif

#endif /* INC_EXT_DRIVERS_CHARGER_H_ */
