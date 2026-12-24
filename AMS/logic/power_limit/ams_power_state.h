/* Production integration boundary for DADEKF -> SoH -> SoP -> CAN. */

#ifndef INC_SOP_AMS_POWER_STATE_H_
#define INC_SOP_AMS_POWER_STATE_H_

#include <stdbool.h>
#include <stdint.h>

#include "logic/estimator/ams_soc_ekf.h"
#include "logic/cells/ams_measurement.h"
#include "logic/health/ams_soh.h"
#include "logic/current/ams_fuse_heat.h"
#include "logic/current/ams_fuse_observer.h"
#include "logic/power_limit/ams_power_strategy.h"
#include "logic/power_limit/ams_sop.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    ams_sop_operating_mode_t operating_mode;
    uint8_t discharge_authorized;
    uint8_t charger_authorized;
    uint8_t regen_authorized;
    uint8_t current_calibrated;
    uint8_t current_polarity_validated;
    ams_mission_profile_t requested_mission;
    uint8_t mission_request_valid;
    uint8_t stationary_confirmed;
    uint8_t fuse_model_validated;
    uint8_t fuse_first_drive_reviewed;
} ams_power_policy_t;

/* Small immutable transport snapshot. The application publishes/copies this
 * under its existing short RTOS critical sections rather than sharing the full
 * solver state across task priorities. */
typedef struct
{
    uint32_t generation;
    uint32_t measurement_sequence;
    uint32_t measurement_timestamp_ms;
    uint32_t solve_timestamp_ms;
    uint32_t reason_flags;
    float discharge_current_a[AMS_SOP_HORIZONS];
    float charge_current_a[AMS_SOP_HORIZONS];
    float discharge_power_w_1s;
    float charge_power_w_1s;
    float capacity_soh;
    float capacity_soh_lower;
    float resistance_growth_upper;
    uint8_t discharge_binding[AMS_SOP_HORIZONS];
    uint8_t charge_binding[AMS_SOP_HORIZONS];
    uint8_t discharge_limiting_segment[AMS_SOP_HORIZONS];
    uint8_t charge_limiting_segment[AMS_SOP_HORIZONS];
    uint8_t capacity_confidence_pct;
    uint8_t resistance_confidence_pct;
    uint8_t capacity_valid;
    uint8_t resistance_valid;
    float fuse_utilization;
    float minimum_core_temp_c;
    float thermal_energy_to_target_wh;
    uint16_t strategy_reason_flags;
    uint8_t mission_profile;
    uint8_t mission_horizon_index;
    uint8_t thermal_ready;
    uint8_t r0_bootstrap_progress_pct;
    uint8_t fuse_authority_valid;
    uint8_t limp_latched;
    uint8_t valid;
    uint8_t authority_valid;
} ams_power_can_snapshot_t;

typedef struct
{
    ams_sop_config_t sop_config;
    ams_soh_config_t soh_config;
    ams_fuse_observer_config_t fuse_config;
    ams_power_strategy_config_t strategy_config;
    ams_soh_estimator_t soh;
    ams_fuse_observer_t fuse;
    ams_power_strategy_state_t strategy;
    ams_fuse_observer_result_t fuse_result;
    ams_power_strategy_result_t strategy_result;
    ams_sop_result_t raw_result;
    ams_sop_result_t strategy_limited_result;
    ams_sop_result_t published_result;
    ams_power_can_snapshot_t can_snapshot;
    uint32_t update_count;
    uint32_t valid_count;
    uint32_t invalid_count;
    uint32_t numeric_failure_count;
    uint32_t hold_count; /* Rejected scans that kept the last limit. */
    uint32_t last_update_tick;
    uint32_t last_valid_tick;
    uint32_t last_solver_status;
    uint32_t estimator_good_tick; /* Last update with no estimator fault. */
    uint8_t limit_held; /* published_result is kept from an earlier scan. */
    uint8_t backup_active; /* published_result is the backup limit. */
    float backup_power_w;
    uint32_t backup_good_tick;
    uint32_t backup_bad_tick;
    uint32_t first_update_tick;
    float discharge_soc_hold_reference;
    float charge_soc_hold_reference;
    double discharge_soc_hold_charge_as;
    double charge_soc_hold_charge_as;
    uint8_t discharge_soc_hold_active;
    uint8_t charge_soc_hold_active;
    ams_fuse_heat_t fuse_heat; /* New fuse model, watching only. */
} ams_power_state_t;

/* A rejected scan keeps the last limit for up to this long after the last good
 * solve. */
#if AMS_TEST_RELAXED
#define AMS_POWER_LIMIT_HOLD_MS 1000u
#else
#define AMS_POWER_LIMIT_HOLD_MS 250u
#endif
/* AMS_TEST_RELAXED: limit without the estimator, see backup_limit(). */
#define AMS_POWER_BACKUP_A            35.0f
#define AMS_POWER_BACKUP_MIN_CELL_MV  3300u
#define AMS_POWER_BACKUP_MAX_DECI_C   450
#define AMS_POWER_BACKUP_MAX_AGE_MS   1000u
#define AMS_POWER_BACKUP_RETRY_MS     1000u
#define AMS_POWER_BACKUP_START_MS     30000u

void ams_power_state_init(ams_power_state_t *state);
void ams_power_state_invalidate(ams_power_state_t *state,
                                uint32_t now_ms,
                                uint32_t reason_flags);
/* Keep the new fuse model's clock running when no measurement arrived.
 * ams_power_state_update() feeds it every measurement. */
void ams_power_state_fuse_heat_missed(ams_power_state_t *state,
                                      uint32_t now_ms);
/* How much longer a held limit may stay, or UINT32_MAX if none is held. At 0
 * the caller must invalidate it. */
uint32_t ams_power_state_hold_left_ms(const ams_power_state_t *state,
                                      uint32_t now_ms);
bool ams_power_state_update(ams_power_state_t *state,
                            const ams_measurement_snapshot_t *measurement,
                            const ams_estimator_t *estimator,
                            const ams_power_policy_t *policy,
                            uint32_t now_ms,
                            float elapsed_s);

#ifdef __cplusplus
}
#endif

#endif /* INC_SOP_AMS_POWER_STATE_H_ */
