/*
 * accumulator.h
 *
 *  Created on: Feb 1, 2024
 *      Author: Mahad Faisal* (current implementation, 2026)
 *      First version by: Cole Bardin
 */

#ifndef INC_EXT_DRIVERS_ACCUMULATOR_H_
#define INC_EXT_DRIVERS_ACCUMULATOR_H_

#include <stdbool.h>
#include "config/ams_build_profile.h"
#include "logic/cells/ams_cell_observation.h"
#include "stm32f7xx_hal.h"
#include "drivers/pack_monitor/adbms2950.h"
#include "drivers/cell_monitor/adbms6830_functions.h"

/* SMB Macros */
#define NSEGS 1
#define NCELLS AMS_PACK_CELLS_PER_SEGMENT
#define NTEMPS AMS_PACK_TEMPS_PER_SEGMENT
#define MUX_ADDR7_00 0x4C
#define MUX_ADDR7_01 0x4D
#define MUX_ADDR7_02 0x4E
#define VNTC 5.0
#define BALANCE_START_MV             4100u
#define BALANCE_ON_DELTA_MV            20u
#define BALANCE_MAX_CELLS_PER_SEG       4u
/* Treat SMB balance resistors as 20 ohm / 0.75 W until assembly confirms otherwise. */
#define BALANCE_PWM_DUTY       PWM_33_0_PCT
#define ACCUMULATOR_CELL_STALE_TIMEOUT_MS      2500u
#define ACCUMULATOR_CELL_MAX_CONSEC_MISSES     3u /* VOLTAGE_READ_FAULT_CONFIRM_SCANS - 1 */
#define ACCUMULATOR_CELL_VALID_MIN_MV          500u
#define ACCUMULATOR_CELL_VALID_MAX_MV          5000u
#define ACCUMULATOR_TEMP_STALE_TIMEOUT_MS      12000u
#define ACCUMULATOR_TEMP_MAX_CONSEC_MISSES     29u
/* A failed thermistor visit is repeated on the next scan. The sensor is lost on
 * the 15th failure in a row: at most 0.8 s + 14 scans after its last good read.
 * Lost cell data trips on its own, sooner limit. */
#define ACCUMULATOR_TEMP_FAILED_VISIT_LIMIT    15u
/* At 10 Hz: 800 ms sweep, 2200 ms for repeated visits, 3000 ms deadline. It only
 * matters when no visits happen at all; failed visits have their own limit. */
#define ACCUMULATOR_TEMP_REVISIT_TIMEOUT_MS \
    ((ACCUMULATOR_TEMP_MAX_CONSEC_MISSES + 1u) * ((1000u + AMS_ADBMS_SCAN_HZ - 1u) / AMS_ADBMS_SCAN_HZ))
#define ACCUMULATOR_TEMP_FILTER_TAU_MS \
    (7u * 8u * ((1000u + AMS_ADBMS_SCAN_HZ - 1u) / AMS_ADBMS_SCAN_HZ))
/* One overflow-safe policy for acquisition and downstream consumers. */
static inline bool ams_temperature_age_fresh(uint32_t age, uint32_t elapsed)
{
    const uint32_t limit = (ACCUMULATOR_TEMP_REVISIT_TIMEOUT_MS <
                           ACCUMULATOR_TEMP_STALE_TIMEOUT_MS) ?
                           ACCUMULATOR_TEMP_REVISIT_TIMEOUT_MS :
                           ACCUMULATOR_TEMP_STALE_TIMEOUT_MS;
    return age <= limit && elapsed <= limit - age;
}
/* The vehicle can report a degraded segment with up to two missing sensors. */
static inline bool ams_temperature_coverage_ok(uint32_t usable_mask)
{
    uint32_t missing = ((1UL << NTEMPS) - 1UL) & ~usable_mask;
#if AMS_TEST_RELAXED
    /* Half of a segment's sensors are enough, with a warning. */
    for(uint32_t allowed = NTEMPS / 2u; (allowed != 0u) && (missing != 0u); allowed--)
    {
        missing &= missing - 1u;
    }
#elif AMS_VEHICLE_60S
    if(missing != 0u)
    {
        missing &= missing - 1u;
    }
    if(missing != 0u)
    {
        missing &= missing - 1u;
    }
#endif
    return missing == 0u;
}
#define ACCUMULATOR_TEMP_VALID_MIN_DECI_C      (-400)
#define ACCUMULATOR_TEMP_VALID_MAX_DECI_C      1500
#define ACCUMULATOR_TEMP_IMPLAUSIBLE_JUMP_DECI_C 250
#define ACCUMULATOR_TEMP_RATE_WARN_DECI_C_PER_S 50
#define ACCUMULATOR_TEMP_FILTER_ALPHA_NUM     1
#define ACCUMULATOR_TEMP_FILTER_ALPHA_DEN     8

#define ACCUMULATOR_CELL_IMPLAUSIBLE_JUMP_MV  250u
#define ACCUMULATOR_CELL_STUCK_SAME_COUNT     120u


/* Single-SMB CAN/logging bench topology:
 *   MCU SPI6 + CS_B/PE4 -> ADBMS6822 -> one ADBMS6830B SMB.
 * The standalone ADBMS2950 evaluation path is disabled in this release so a
 * missing APM cannot disturb the validated one-SMB transport test.  The shared
 * source still supports the APM/final-ring profile through explicit overrides. */
#ifndef AMS_APM_STANDALONE_EVAL_BENCH
#define AMS_APM_STANDALONE_EVAL_BENCH 0
#endif

#ifndef AMS_ENABLE_APM_2950
#define AMS_ENABLE_APM_2950 0
#endif

#ifndef AMS_HIL_REPLACE_ADBMS
#define AMS_HIL_REPLACE_ADBMS 0
#endif

/* GPO1/GPO2 drive the APM high-voltage divider enables.  Leave them forced
 * low for first hardware tests; current measurement does not require them. */
#ifndef AMS_APM_ENABLE_HV_DIVIDERS
#define AMS_APM_ENABLE_HV_DIVIDERS 0
#endif

#define ACCUMULATOR_APM_SAMPLE_STALE_TIMEOUT_MS 2500u

/* Keep one storage slot so the disabled APM object remains standard C. */
#define NAPMS 1
#define HVEN1 GPO1
#define HVEN2 GPO2

/* The pack configuration owns both storage and physical chain length. */
#ifndef NSMBS
#define NSMBS AMS_PACK_SEGMENTS
#endif
#ifndef ACCUMULATOR_PHYSICAL_CHAIN_COUNT
#define ACCUMULATOR_PHYSICAL_CHAIN_COUNT NSMBS
#endif
#if NSMBS != AMS_PACK_SEGMENTS || ACCUMULATOR_PHYSICAL_CHAIN_COUNT != AMS_PACK_SEGMENTS
#error "Logical and physical SMB counts must match the configured pack"
#endif
#ifndef ACCUMULATOR_SMB_STRING
#if AMS_ENABLE_APM_2950 && !AMS_APM_STANDALONE_EVAL_BENCH
/* Final ring: five SMBs are the leading String-A subset; the ADBMS2950 is
 * addressed independently from String B. */
#define ACCUMULATOR_SMB_STRING STRING_A
#else
/* The four-SMB pack uses the onboard CS_B path without reversing the chain. */
#define ACCUMULATOR_SMB_STRING STRING_B
#endif
#endif

static inline uint16_t accumulator_required_cell_count(void)
{
    uint16_t n = 0u;
    for(uint8_t seg = 0u; seg < NSMBS; seg++) n += ams_observed_segment_cell_count(seg);
    return n;
}

/* The 60S vehicle variant has four 15-cell SMBs. Keep the separate
 * five-segment vehicle contract for other configurations. */
#if AMS_BUILD_PROFILE == AMS_PROFILE_VEHICLE
#if AMS_VEHICLE_60S
#if NSMBS != 4 || ACCUMULATOR_PHYSICAL_CHAIN_COUNT != 4 || AMS_PACK_CELLS_PER_SEGMENT != 15 || AMS_PACK_TEMPS_PER_SEGMENT != 24
#error "The 60S car requires four physical SMBs with 15 cells and 24 temperatures each"
#endif
#elif NSMBS != 5 || ACCUMULATOR_PHYSICAL_CHAIN_COUNT != 5
#error "Standard vehicle profile requires five logical and physical SMBs"
#endif
#endif
#if (AMS_BUILD_PROFILE == AMS_PROFILE_VEHICLE) && AMS_ENABLE_APM_2950
#error "Vehicle variant excludes the ADBMS2950/APM"
#endif

typedef struct
{
	float total_volt;
	/* Sum of observed cells; complete pack voltage only when all 60 are usable. */
	float observed_sum_volt;
	float max_temp;
	float avg_temp;
	float max_volt;
	float min_volt;
	uint16_t valid_voltage_count;
	uint16_t valid_temp_count;

	int16_t temp_deci_c[NSMBS][NTEMPS];
	int16_t temp_raw_code[NSMBS][NTEMPS];
	int16_t temp_filtered_deci_c[NSMBS][NTEMPS];
	bool temp_sensor_valid[NSMBS][NTEMPS];
	uint32_t temp_filter_valid_mask[NSMBS];
	uint32_t temp_last_update_ms[NSMBS][NTEMPS];
	/* Legacy field name retained for consumers; now mirrors failed visits,
     * not unrelated acquisition iterations. */
	uint8_t temp_consecutive_misses[NSMBS][NTEMPS];
    /* A failed scheduled visit invalidates channel availability until a
     * new valid sample arrives. Revisit age independently detects stalls. */
    uint8_t temp_failed_visits[NSMBS][NTEMPS];
    uint32_t temp_step_last_ms;
    uint32_t temp_step_max_ms;
    uint32_t temp_visit_generation_consumed;
    uint32_t temp_sample_generation_consumed[NSMBS][NTEMPS];
    uint32_t temp_seen_mask[NSMBS];
    uint8_t temp_sample_status[NSMBS][NTEMPS];
    uint32_t temp_sweep_seen_mask[NSMBS];
    uint32_t temp_sweep_count;
    uint32_t temp_last_sweep_tick;
    uint32_t temp_last_sweep_span_ms;
    uint32_t temp_sweep_start_tick;
    bool temp_sweep_started;
    uint32_t temp_oldest_required_age_ms;
    uint32_t temp_stats_tick;

	uint32_t updated_temp_mask[NSMBS];
	uint32_t usable_temp_mask[NSMBS];
	uint32_t stale_temp_mask[NSMBS];
	uint32_t invalid_temp_mask[NSMBS];
	uint32_t temp_open_mask[NSMBS];
	uint32_t temp_short_mask[NSMBS];
	uint32_t temp_jump_mask[NSMBS];
	uint32_t temp_rate_rise_mask[NSMBS];

	uint16_t updated_temp_count;
	uint16_t usable_temp_count;
	uint16_t stale_temp_count;
	uint16_t invalid_temp_count;
	uint16_t temp_open_count;
	uint16_t temp_short_count;
	uint16_t temp_jump_count;
	uint16_t temp_rate_rise_count;
	int16_t max_temp_deci_c;
	int16_t min_temp_deci_c;
	int16_t filtered_max_temp_deci_c;
	int16_t filtered_min_temp_deci_c;
	int16_t filtered_avg_temp_deci_c;
	int16_t temp_max_rate_deci_c_per_s;
	uint8_t max_temp_seg;
	uint8_t max_temp_sensor;
	uint8_t min_temp_seg;
	uint8_t min_temp_sensor;
	uint8_t temp_max_rate_seg;
	uint8_t temp_max_rate_sensor;
	bool temp_full_updated;
	bool temp_full_usable;
	bool temp_startup_scan_complete;

	uint16_t cell_voltage_mv[NSMBS][NCELLS];
	uint16_t cell_voltage_avg8_mv[NSMBS][NCELLS];
	uint16_t cell_voltage_iir_mv[NSMBS][NCELLS];
	uint16_t avg8_usable_voltage_mask[NSMBS];
	uint16_t iir_usable_voltage_mask[NSMBS];
	bool cell_voltage_valid[NSMBS][NCELLS];
	uint32_t cell_voltage_last_update_ms[NSMBS][NCELLS];
	uint8_t cell_voltage_consecutive_misses[NSMBS][NCELLS];
	uint8_t cell_voltage_same_count[NSMBS][NCELLS];
	uint32_t hil_cell_last_update_ms[NSMBS][NCELLS];
	uint32_t hil_temp_last_update_ms[NSMBS][NTEMPS];
	uint16_t hil_cell_seen_mask[NSMBS];
	uint32_t hil_temp_seen_mask[NSMBS];

	uint16_t updated_voltage_mask[NSMBS];
	uint16_t usable_voltage_mask[NSMBS];
	uint16_t pec_fail_voltage_mask[NSMBS];
	uint16_t stale_voltage_mask[NSMBS];
	uint16_t voltage_jump_mask[NSMBS];
	uint16_t voltage_stuck_mask[NSMBS];

	uint16_t updated_voltage_count;
	uint16_t usable_voltage_count;
	uint16_t stale_voltage_count;
	uint16_t pec_fail_cell_count;
	uint16_t voltage_jump_cell_count;
	uint16_t voltage_stuck_cell_count;
	uint16_t voltage_max_delta_mv;
	uint16_t max_voltage_mv;
	uint16_t min_voltage_mv;
	uint8_t max_voltage_seg;
	uint8_t max_voltage_cell;
	uint8_t min_voltage_seg;
	uint8_t min_voltage_cell;
	uint8_t voltage_max_delta_seg;
	uint8_t voltage_max_delta_cell;
	bool voltage_full_updated;
	bool voltage_full_usable;
	bool voltage_startup_scan_complete;

	/* The ADBMS wake/conversion delays use this timer as their microsecond
	 * timebase.  Keep the startup result explicit: a populated timer handle is
	 * not proof that HAL_TIM_Base_Start() succeeded. */
	bool delay_timer_ready;
	HAL_StatusTypeDef delay_timer_status;
	/* Read-only measurement/diagnostic traffic may remain usable even when the
	 * full safety-ready decision is blocked by a reported CSxFLT.  This flag is
	 * established only after identity, configuration and non-CS diagnostics are
	 * transport-clean.  It never authorizes balancing or BMS_OK. */
	bool smb_transport_ready;
	bool smb_ready;
	HAL_StatusTypeDef smb_init_status;
	bool apm_ready;
	HAL_StatusTypeDef apm_init_status;
	/* One-shot proof that the immediately preceding SMB scan completed while
	 * the complete mixed ring was awake.  accumulator_read_apm() consumes this
	 * token before broadcasting SNAP/UNSNAP commands. */
	bool apm_full_ring_awake_token;

    /* Last hardware balancing transition result.  MUTE is the fast inhibit;
     * durable_zero_verified is the persistent safe state after DCC/PWM zero
     * has been written and read back.  Keep these separate because the
     * ADBMS watchdog can clear MUTE while zeroed PWM/DCC remains safe. */
    bool last_balance_mute_ok;
    bool last_balance_durable_zero_verified;
    bool last_balance_unmute_ok;
    uint8_t last_balance_inhibit_reason;

	/* Chips read again after a reset: their missing readings are expected. */
	uint8_t recovering_chip_mask;

	adbms2950_asic apm_ics[NAPMS];
	adbms2950_driver_t apm;

	adbms6830_asic smb_ics[NSMBS];
	adbms6830_driver_t smb;
} accumulator_t;

#if AMS_TEST_RELAXED
/* More than two missing in a segment: BMS_OK would be off without the switch. */
static inline bool ams_missing_thermistors_would_block(const accumulator_t *acc)
{
    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        uint32_t missing = ((1UL << NTEMPS) - 1UL) & (~acc->usable_temp_mask[seg] |
            acc->temp_open_mask[seg] | acc->temp_short_mask[seg]);
        for(uint8_t i = 0u; (i < 2u) && (missing != 0u); i++) missing &= missing - 1u;
        if(missing != 0u) return true;
    }
    return false;
}
#endif

static inline uint32_t ams_temperature_coverage_mask(const accumulator_t *acc, uint8_t segment)
{
    const uint32_t usable = acc->usable_temp_mask[segment];
#if AMS_VEHICLE_60S
    /* A diagnosed open or short has no new temperature to contribute.
     * Keep the normal lost-coverage confirmation if too many are affected. */
    const uint32_t degraded = usable &
        ~(acc->temp_open_mask[segment] | acc->temp_short_mask[segment]);
    if(ams_temperature_coverage_ok(degraded))
    {
        return degraded;
    }
#endif
    return usable;
}

void accumulator_init(accumulator_t *dev,
				      SPI_HandleTypeDef *hspi,
					  GPIO_TypeDef *cs_port_a,
					  GPIO_TypeDef *cs_port_b,
					  uint16_t cs_pin_a,
					  uint16_t cs_pin_b,
					  TIM_HandleTypeDef* htim
					  );
int accumulator_read_volt(accumulator_t *dev);
/* Run a complete C-path baseline/even/odd sense-path diagnostic, then always
 * restore and validate a normal redundant C/S conversion before returning.
 * The result identifies an electrical sense-path open; it cannot distinguish
 * a blown 1 A fuse from a wire, connector, tab, trace or resistor open. */
int accumulator_run_c_open_wire_diagnostic(
    accumulator_t *dev,
    adbms6830_open_wire_result_t *result);
/* Read the String-B APM after a successful accumulator_read_volt() has woken
 * the complete mixed ring.  The one-shot readiness token is consumed even if
 * the APM transaction fails.  Standalone service reads must use the driver
 * API and resynchronize SMB counter tracking after their transaction. */
int accumulator_read_apm(accumulator_t *dev, uint32_t now_ms);
int accumulator_read_temp(accumulator_t *dev);
int accumulator_prepare_temp(accumulator_t *dev);
int smb_prepare_temp(adbms6830_driver_t *dev);
int accumulator_set_temp_ch(accumulator_t *dev, uint8_t channel);
int accumulator_stat_temp(accumulator_t *dev);
int accumulator_set_mux_ch(accumulator_t *dev, uint8_t channel, uint8_t addr7);
void accumulator_update_voltage_stats(accumulator_t *dev);
void accumulator_update_voltage_stats_at(accumulator_t *dev, uint32_t now_ms);
bool accumulator_cell_voltage_usable(const accumulator_t *dev, uint8_t seg, uint8_t cell);
uint16_t accumulator_cell_voltage_mv(const accumulator_t *dev, uint8_t seg, uint8_t cell);
void accumulator_update_temp_stats(accumulator_t *dev);
void accumulator_update_temp_stats_at(accumulator_t *dev, uint32_t now_ms);
bool accumulator_temp_sensor_usable(const accumulator_t *dev, uint8_t seg, uint8_t sensor);
int16_t accumulator_temp_deci_c(const accumulator_t *dev, uint8_t seg, uint8_t sensor);
uint8_t accumulator_configured_smb_count(const accumulator_t *dev);
/* Validate the immutable assumptions that make leading-subset transactions
 * safe in the final mixed ring.  This is deliberately independent of APM
 * sample health: the APM remains advisory, but a corrupted device order,
 * pointer, shared-bus binding or write-end assignment must stop all writes. */
bool accumulator_final_ring_topology_valid(const accumulator_t *dev);
/* True when the verified outbound CFGB/PWM shadow requests at least one
 * discharge path.  It does not independently read hardware; set/clear APIs
 * already perform the authoritative readback before returning success. */
bool accumulator_balance_shadow_active(const accumulator_t *dev);
uint16_t accumulator_balance_shadow_mask(const accumulator_t *dev, uint8_t seg);
/* Compute the exact balancing selection without changing the ADBMS register
 * shadow or touching the bus.  This supports safe policy validation while
 * physical balancing is inhibited. */
bool accumulator_plan_balance(const accumulator_t *dev,
                              uint16_t planned_mask[NSMBS]);
typedef enum
{
    ACCUMULATOR_BALANCE_INHIBIT_NONE = 0,
    ACCUMULATOR_BALANCE_INHIBIT_USER,
    ACCUMULATOR_BALANCE_INHIBIT_VOLTAGE,
    ACCUMULATOR_BALANCE_INHIBIT_TEMP,
    ACCUMULATOR_BALANCE_INHIBIT_COMM,
    ACCUMULATOR_BALANCE_INHIBIT_ADBMS_HEALTH,
    ACCUMULATOR_BALANCE_INHIBIT_SHUTDOWN,
    ACCUMULATOR_BALANCE_INHIBIT_CONFIG,
    ACCUMULATOR_BALANCE_INHIBIT_WRITE_FAILURE
} accumulator_balance_inhibit_reason_t;

int accumulator_set_balance(accumulator_t *dev);
int accumulator_clear_balance(accumulator_t *dev);
/* Start the cell-chip chain again from its power-up state (about 0.4 s). Only
 * with BMS_OK low: no cell data exists meanwhile. True when it is usable. */
bool accumulator_restart_smb(accumulator_t *dev,
                             adbms6830_cooperative_wait_fn_t wait_fn,
                             adbms6830_time_us_fn_t time_fn,
                             void *ctx);
/* After a chip reset. All its cells and temperatures count as missing. */
void accumulator_invalidate_chip(accumulator_t *dev, uint8_t ic);
/* A write always reaches the whole chain: the other chips get the settings they
 * already have. True once everything reads back right. */
bool accumulator_rewrite_chip_settings(accumulator_t *dev, uint8_t ic);
int accumulator_emergency_balance_inhibit(accumulator_t *dev,
                                          accumulator_balance_inhibit_reason_t reason);
int accumulator_balance_requalify_and_unmute(accumulator_t *dev);
int accumulator_hil_ingest_cell_triplet(accumulator_t *dev,
                                        uint8_t seg,
                                        uint8_t first_cell,
                                        const uint16_t cell_mv[3],
                                        uint32_t now_ms);
int accumulator_hil_ingest_temp_triplet(accumulator_t *dev,
                                        uint8_t seg,
                                        uint8_t first_sensor,
                                        const int16_t temp_deci_c[3],
                                        uint32_t now_ms);
void accumulator_hil_refresh_update_masks(accumulator_t *dev,
                                          uint32_t now_ms,
                                          uint32_t timeout_ms);

#endif /* INC_EXT_DRIVERS_ACCUMULATOR_H_ */
