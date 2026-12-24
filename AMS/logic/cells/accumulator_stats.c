/*
 * accumulator_stats.c
 *
 *  Created on: Feb 1, 2024
 *      Author: Mahad Faisal* (current implementation, 2026)
 *      First version by: Cole Bardin
 *
 * Cell voltage and temperature statistics, validity and invalidation.
 */

#include "logic/cells/accumulator_internal.h"
#include "logic/cells/thermistor_model.h"
#include <math.h>
#include <string.h>

static uint16_t accumulator_count_bits(uint16_t mask);
static uint16_t accumulator_count_bits32(uint32_t mask);

void accumulator_invalidate_cell_voltage_authority(accumulator_t *dev)
{
    if(dev == NULL)
    {
        return;
    }

    /* A C-path open-wire conversion overwrites the authoritative C result
     * registers.  If the mandatory restoring conversion fails, no previously
     * cached sample may remain advertised as current merely until its normal
     * freshness timeout expires.  Preserve numeric values/timestamps for
     * service forensics, but invalidate every publication and driver mask
     * immediately. */
    memset(dev->cell_voltage_valid, 0, sizeof(dev->cell_voltage_valid));
    memset(dev->updated_voltage_mask, 0, sizeof(dev->updated_voltage_mask));
    memset(dev->usable_voltage_mask, 0, sizeof(dev->usable_voltage_mask));
    memset(dev->pec_fail_voltage_mask, 0, sizeof(dev->pec_fail_voltage_mask));
    memset(dev->stale_voltage_mask, 0, sizeof(dev->stale_voltage_mask));
    for(uint8_t seg = 0u;
        seg < (uint8_t)(((dev->smb.num_ics > 0) &&
                         (dev->smb.num_ics <= NSMBS)) ?
                            dev->smb.num_ics : 0);
        seg++)
    {
        dev->stale_voltage_mask[seg] =
            (NCELLS >= 16u) ? UINT16_MAX :
            (uint16_t)((1u << NCELLS) - 1u);
    }
    memset(dev->smb.last_cell_updated_mask, 0,
           sizeof(dev->smb.last_cell_updated_mask));
    memset(dev->smb.last_cell_pec_mask, 0,
           sizeof(dev->smb.last_cell_pec_mask));
    dev->updated_voltage_count = 0u;
    dev->usable_voltage_count = 0u;
    dev->stale_voltage_count = (uint16_t)(NCELLS *
        (uint16_t)(((dev->smb.num_ics > 0) &&
                    (dev->smb.num_ics <= NSMBS)) ?
                       dev->smb.num_ics : 0));
    dev->pec_fail_cell_count = 0u;
    dev->voltage_full_updated = false;
    dev->voltage_full_usable = false;
}

void accumulator_invalidate_chip(accumulator_t *dev, uint8_t ic)
{
    if((dev == NULL) || (ic >= NSMBS))
    {
        return;
    }

    memset(dev->cell_voltage_valid[ic], 0, sizeof(dev->cell_voltage_valid[ic]));
    dev->usable_voltage_count -= accumulator_count_bits(dev->usable_voltage_mask[ic]);
    dev->updated_voltage_count -= accumulator_count_bits(dev->updated_voltage_mask[ic]);
    dev->usable_voltage_mask[ic] = 0u;
    dev->updated_voltage_mask[ic] = 0u;
    dev->avg8_usable_voltage_mask[ic] = 0u;
    dev->iir_usable_voltage_mask[ic] = 0u;
    dev->smb.last_cell_updated_mask[ic] = 0u;
    dev->voltage_full_updated = false;
    dev->voltage_full_usable = false;

    memset(dev->temp_sensor_valid[ic], 0, sizeof(dev->temp_sensor_valid[ic]));
    dev->usable_temp_count -= accumulator_count_bits32(dev->usable_temp_mask[ic]);
    dev->updated_temp_count -= accumulator_count_bits32(dev->updated_temp_mask[ic]);
    dev->usable_temp_mask[ic] = 0u;
    dev->updated_temp_mask[ic] = 0u;
    dev->temp_filter_valid_mask[ic] = 0u;
    dev->smb.last_temp_updated_mask[ic] = 0u;
    dev->temp_full_usable = false;
}

float convert_adc_to_volt(int value)
{
	/* Convert before adding the signed offset so even an adversarial full-range
	 * int input cannot overflow in integer arithmetic. */
	return ((float)value + 10000.0f) * 0.000150f;
}

static uint16_t accumulator_code_to_mv(int16_t code)
{
    /* ADBMS6830 cell codes use V = (code + 10000) * 150 uV.
     * 0x0000 is therefore a valid 1.500 V measurement and must reach the
     * severe-undervoltage policy.  Only 0x8000 is the reset/clear sentinel. */
    if(code == INT16_MIN)
    {
        return 0u;
    }

    float volts = convert_adc_to_volt(code);

    if(!isfinite(volts) || (volts < 0.0f))
    {
        return 0u;
    }

    if(volts >= 65.535f)
    {
        return UINT16_MAX;
    }

    return (uint16_t)((volts * 1000.0f) + 0.5f);
}

static uint16_t accumulator_expected_cell_count(const accumulator_t *dev)
{
    (void)dev;

    /* Required observations come from the compile-time topology and explicit
     * TESTDAY C1 exception, never from a reduced live device count. The
     * physical topology is still 5 x 15; TESTDAY output release stays locked. */
    return accumulator_required_cell_count();
}

static uint16_t accumulator_count_bits(uint16_t mask)
{
    uint16_t count = 0u;

    while(mask != 0u)
    {
        count += (uint16_t)(mask & 1u);
        mask >>= 1u;
    }

    return count;
}

static uint16_t accumulator_count_bits32(uint32_t mask)
{
    uint16_t count = 0u;

    while(mask != 0u)
    {
        count += (uint16_t)(mask & 1u);
        mask >>= 1u;
    }

    return count;
}

bool accumulator_cell_voltage_usable(const accumulator_t *dev, uint8_t seg, uint8_t cell)
{
    if((dev == NULL) || (seg >= NSMBS) || (cell >= NCELLS))
    {
        return false;
    }

    return ((dev->usable_voltage_mask[seg] & (uint16_t)(1u << cell)) != 0u);
}

uint16_t accumulator_cell_voltage_mv(const accumulator_t *dev, uint8_t seg, uint8_t cell)
{
    if((dev == NULL) || (seg >= NSMBS) || (cell >= NCELLS))
    {
        return 0u;
    }

    return accumulator_cell_voltage_usable(dev, seg, cell) ? dev->cell_voltage_mv[seg][cell] : 0u;
}

void accumulator_update_voltage_stats_at(accumulator_t *dev, uint32_t now_ms)
{
    if(dev == NULL)
    {
        return;
    }

    uint32_t now = now_ms;
    uint16_t expected_count = accumulator_expected_cell_count(dev);
    uint16_t updated_count = 0u;
    uint16_t usable_count = 0u;
    uint16_t stale_count = 0u;
    uint16_t pec_fail_count = 0u;
    uint16_t jump_count = 0u;
    uint16_t stuck_count = 0u;
    uint16_t max_delta_mv = 0u;
    uint16_t max_mv = 0u;
    uint16_t min_mv = UINT16_MAX;
    float total = 0.0f;

    uint8_t max_seg = 0u;
    uint8_t max_cell = 0u;
    uint8_t min_seg = 0u;
    uint8_t min_cell = 0u;
    uint8_t max_delta_seg = 0u;
    uint8_t max_delta_cell = 0u;

    uint8_t ic_count = accumulator_configured_smb_count(dev);
    adbms6830_asic *smb_ics = (dev->smb.ics != NULL) ? dev->smb.ics : dev->smb_ics;

    for(uint8_t ic = 0u; ic < NSMBS; ic++)
    {
        dev->updated_voltage_mask[ic] = 0u;
        dev->usable_voltage_mask[ic] = 0u;
        dev->pec_fail_voltage_mask[ic] = 0u;
        dev->stale_voltage_mask[ic] = 0u;
        dev->voltage_jump_mask[ic] = 0u;
        dev->voltage_stuck_mask[ic] = 0u;
        dev->avg8_usable_voltage_mask[ic] = 0u;
        dev->iir_usable_voltage_mask[ic] = 0u;
    }

    for(uint8_t ic = 0u; ic < ic_count; ic++)
    {
        uint16_t read_updated_mask = 0u;
        uint16_t read_pec_mask = 0u;

        if(ic < ADBMS6830_MAX_TRACKED_ICS)
        {
            read_updated_mask = dev->smb.last_cell_updated_mask[ic];
            read_pec_mask = dev->smb.last_cell_pec_mask[ic];
        }

        dev->pec_fail_voltage_mask[ic] = (uint16_t)(read_pec_mask & ((1u << NCELLS) - 1u));
        pec_fail_count += accumulator_count_bits(dev->pec_fail_voltage_mask[ic]);

        for(uint8_t cell = 0u; cell < NCELLS; cell++)
        {
            uint16_t bit = (uint16_t)(1u << cell);
            if((ams_observed_cell_mask(ic) & bit) == 0u)
            {
                dev->cell_voltage_valid[ic][cell] = false;
                continue;
            }
            bool updated_this_scan = ((read_updated_mask & bit) != 0u);
            bool usable = false;

            if(updated_this_scan)
            {
                int16_t code = smb_ics[ic].cell.c_codes[cell];
                uint16_t mv = accumulator_code_to_mv(code);

                if((mv >= ACCUMULATOR_CELL_VALID_MIN_MV) &&
                   (mv <= ACCUMULATOR_CELL_VALID_MAX_MV))
                {
                    bool had_previous = dev->cell_voltage_valid[ic][cell];
                    uint16_t previous_mv = dev->cell_voltage_mv[ic][cell];

                    if(had_previous)
                    {
                        uint16_t delta_mv = (mv >= previous_mv) ?
                                            (uint16_t)(mv - previous_mv) :
                                            (uint16_t)(previous_mv - mv);
                        if(delta_mv > max_delta_mv)
                        {
                            max_delta_mv = delta_mv;
                            max_delta_seg = ic;
                            max_delta_cell = cell;
                        }
                        if(delta_mv >= ACCUMULATOR_CELL_IMPLAUSIBLE_JUMP_MV)
                        {
                            dev->voltage_jump_mask[ic] |= bit;
                            jump_count++;
                        }

                        if(mv == previous_mv)
                        {
                            if(dev->cell_voltage_same_count[ic][cell] < UINT8_MAX)
                            {
                                dev->cell_voltage_same_count[ic][cell]++;
                            }
                            if(dev->cell_voltage_same_count[ic][cell] >= ACCUMULATOR_CELL_STUCK_SAME_COUNT)
                            {
                                dev->voltage_stuck_mask[ic] |= bit;
                                stuck_count++;
                            }
                        }
                        else
                        {
                            dev->cell_voltage_same_count[ic][cell] = 0u;
                        }
                    }
                    else
                    {
                        dev->cell_voltage_same_count[ic][cell] = 0u;
                    }

                    dev->cell_voltage_mv[ic][cell] = mv;
                    dev->cell_voltage_valid[ic][cell] = true;
                    dev->cell_voltage_last_update_ms[ic][cell] = now;
                    dev->cell_voltage_consecutive_misses[ic][cell] = 0u;
                    dev->updated_voltage_mask[ic] |= bit;
                    updated_count++;
                }
                else
                {
                    if(dev->cell_voltage_consecutive_misses[ic][cell] < UINT8_MAX)
                    {
                        dev->cell_voltage_consecutive_misses[ic][cell]++;
                    }
                }
            }
            else
            {
                if(dev->cell_voltage_consecutive_misses[ic][cell] < UINT8_MAX)
                {
                    dev->cell_voltage_consecutive_misses[ic][cell]++;
                }
            }

            if(dev->cell_voltage_valid[ic][cell])
            {
                uint32_t age_ms = (uint32_t)(now - dev->cell_voltage_last_update_ms[ic][cell]);

                usable = (age_ms <= ACCUMULATOR_CELL_STALE_TIMEOUT_MS) &&
                         (dev->cell_voltage_consecutive_misses[ic][cell] <= ACCUMULATOR_CELL_MAX_CONSEC_MISSES);

                if(usable)
                {
                    uint16_t mv = dev->cell_voltage_mv[ic][cell];
                    dev->usable_voltage_mask[ic] |= bit;
                    usable_count++;
                    total += ((float)mv / 1000.0f);

                    if(mv > max_mv)
                    {
                        max_mv = mv;
                        max_seg = ic;
                        max_cell = cell;
                    }
                    if(mv < min_mv)
                    {
                        min_mv = mv;
                        min_seg = ic;
                        min_cell = cell;
                    }
                }
            }

            if(!usable)
            {
                dev->stale_voltage_mask[ic] |= bit;
                stale_count++;
            }
        }
    }

    /* Normalize the two non-authoritative voltage products separately.  They
     * never change raw safety usability: AVG8 and IIR are estimator/diagnostic
     * products and may disappear independently without masking a raw fault. */
    for(uint8_t ic = 0u; ic < ic_count; ic++)
    {
        uint16_t avg_updated = dev->smb.last_acell_updated_mask[ic];
        uint16_t avg_pec = dev->smb.last_acell_pec_mask[ic];
        uint16_t iir_updated = dev->smb.last_fcell_updated_mask[ic];
        uint16_t iir_pec = dev->smb.last_fcell_pec_mask[ic];

        for(uint8_t cell = 0u; cell < NCELLS; cell++)
        {
            uint16_t bit = (uint16_t)(1u << cell);
            if((ams_observed_cell_mask(ic) & bit) == 0u)
            {
                dev->cell_voltage_valid[ic][cell] = false;
                continue;
            }
            if(((avg_updated & bit) != 0u) && ((avg_pec & bit) == 0u))
            {
                uint16_t mv = accumulator_code_to_mv(smb_ics[ic].acell.ac_codes[cell]);
                if((mv >= ACCUMULATOR_CELL_VALID_MIN_MV) &&
                   (mv <= ACCUMULATOR_CELL_VALID_MAX_MV))
                {
                    dev->cell_voltage_avg8_mv[ic][cell] = mv;
                    dev->avg8_usable_voltage_mask[ic] |= bit;
                }
            }
            if(dev->smb.filtered_voltage_ready &&
               ((iir_updated & bit) != 0u) && ((iir_pec & bit) == 0u))
            {
                uint16_t mv = accumulator_code_to_mv(smb_ics[ic].fcell.fc_codes[cell]);
                if((mv >= ACCUMULATOR_CELL_VALID_MIN_MV) &&
                   (mv <= ACCUMULATOR_CELL_VALID_MAX_MV))
                {
                    dev->cell_voltage_iir_mv[ic][cell] = mv;
                    dev->iir_usable_voltage_mask[ic] |= bit;
                }
            }
        }
    }

    dev->updated_voltage_count = updated_count;
    dev->usable_voltage_count = usable_count;
    dev->stale_voltage_count = stale_count;
    dev->pec_fail_cell_count = pec_fail_count;
    dev->voltage_jump_cell_count = jump_count;
    dev->voltage_stuck_cell_count = stuck_count;
    dev->voltage_max_delta_mv = max_delta_mv;
    dev->voltage_max_delta_seg = max_delta_seg;
    dev->voltage_max_delta_cell = max_delta_cell;
    dev->valid_voltage_count = usable_count;
    dev->voltage_full_updated = (expected_count > 0u) && (updated_count == expected_count);
    dev->voltage_full_usable = (expected_count > 0u) && (usable_count == expected_count);

    if(dev->voltage_full_updated)
    {
        dev->voltage_startup_scan_complete = true;
    }

    if(usable_count > 0u)
    {
        dev->max_voltage_mv = max_mv;
        dev->min_voltage_mv = min_mv;
        dev->max_voltage_seg = max_seg;
        dev->max_voltage_cell = max_cell;
        dev->min_voltage_seg = min_seg;
        dev->min_voltage_cell = min_cell;
        dev->max_volt = (float)max_mv / 1000.0f;
        dev->min_volt = (float)min_mv / 1000.0f;
        /* An observed partial sum is not a physical pack voltage. */
        dev->total_volt = ((AMS_PHYSICAL_SERIES_CELLS == accumulator_required_cell_count()) &&
                           dev->voltage_full_usable) ? total : 0.0f;
        dev->observed_sum_volt = dev->voltage_full_usable ? total : 0.0f;
    }
    else
    {
        dev->max_voltage_mv = 0u;
        dev->min_voltage_mv = 0u;
        dev->max_voltage_seg = 0u;
        dev->max_voltage_cell = 0u;
        dev->min_voltage_seg = 0u;
        dev->min_voltage_cell = 0u;
        dev->max_volt = 0.0f;
        dev->min_volt = 0.0f;
        dev->total_volt = 0.0f;
        dev->observed_sum_volt = 0.0f;
    }
}

static bool accumulator_temp_code_to_deci_c(int16_t raw,
                                                int16_t *deci_c,
                                                thermistor_status_t *status_out)
{
    thermistor_result_t result = thermistor_from_adbms_raw(
        raw, THERMISTOR_NOMINAL_VREG_V);

    if(status_out != NULL)
    {
        *status_out = result.status;
    }

    if(!result.valid ||
       !isfinite(result.temperature_c) ||
       (result.temperature_c < ((float)ACCUMULATOR_TEMP_VALID_MIN_DECI_C / 10.0f)) ||
       (result.temperature_c > ((float)ACCUMULATOR_TEMP_VALID_MAX_DECI_C / 10.0f)))
    {
        return false;
    }

    if(deci_c != NULL)
    {
        *deci_c = (int16_t)lroundf(result.temperature_c * 10.0f);
    }
    return true;
}

static int16_t accumulator_iir_deci_c(int16_t old_deci_c, int16_t new_deci_c,
                                     uint32_t elapsed_ms)
{
    int64_t den = (int64_t)ACCUMULATOR_TEMP_FILTER_TAU_MS + elapsed_ms;
    int64_t num = (int64_t)old_deci_c * ACCUMULATOR_TEMP_FILTER_TAU_MS +
                  (int64_t)new_deci_c * elapsed_ms;
    num += (num >= 0) ? den / 2 : -(den / 2);
    return (int16_t)(num / den);
}

bool accumulator_temp_sensor_usable(const accumulator_t *dev, uint8_t seg, uint8_t sensor)
{
    if((dev == NULL) || (seg >= NSMBS) || (sensor >= NTEMPS))
    {
        return false;
    }

    return ((dev->usable_temp_mask[seg] & (uint32_t)(1UL << sensor)) != 0u);
}

int16_t accumulator_temp_deci_c(const accumulator_t *dev, uint8_t seg, uint8_t sensor)
{
    if((dev == NULL) || (seg >= NSMBS) || (sensor >= NTEMPS))
    {
        return 0;
    }

    return accumulator_temp_sensor_usable(dev, seg, sensor) ? dev->temp_deci_c[seg][sensor] : 0;
}

void accumulator_update_temp_stats_at(accumulator_t *dev, uint32_t now_ms)
{
    if(dev == NULL)
    {
        return;
    }

    uint32_t now = now_ms;
    bool new_visit = dev->temp_visit_generation_consumed !=
                     dev->smb.temp_visit_generation;
    dev->temp_visit_generation_consumed = dev->smb.temp_visit_generation;
    uint16_t expected_count = (uint16_t)(NSMBS * NTEMPS);
    uint16_t updated_count = 0u;
    uint16_t usable_count = 0u;
    uint16_t stale_count = 0u;
    uint16_t invalid_count = 0u;
    uint16_t open_count = 0u;
    uint16_t short_count = 0u;
    uint16_t jump_count = 0u;
    uint16_t rate_rise_count = 0u;
    int16_t max_deci_c = INT16_MIN;
    int16_t min_deci_c = INT16_MAX;
    int16_t filtered_max_deci_c = INT16_MIN;
    int16_t filtered_min_deci_c = INT16_MAX;
    int16_t max_rate_deci_c_per_s = 0;
    int32_t sum_deci_c = 0;
    int32_t filtered_sum_deci_c = 0;
    uint16_t filtered_count = 0u;
    uint32_t oldest_age = 0u;

    uint8_t ic_count = accumulator_configured_smb_count(dev);
    adbms6830_asic *smb_ics = (dev->smb.ics != NULL) ? dev->smb.ics : dev->smb_ics;

    uint8_t max_seg = 0u;
    uint8_t max_sensor = 0u;
    uint8_t min_seg = 0u;
    uint8_t min_sensor = 0u;
    uint8_t max_rate_seg = 0u;
    uint8_t max_rate_sensor = 0u;

    for(uint8_t ic = 0u; ic < NSMBS; ic++)
    {
        dev->updated_temp_mask[ic] = 0u;
        dev->usable_temp_mask[ic] = 0u;
        dev->stale_temp_mask[ic] = 0u;
        dev->invalid_temp_mask[ic] = 0u;
        dev->temp_open_mask[ic] = 0u;
        dev->temp_short_mask[ic] = 0u;
        dev->temp_jump_mask[ic] = 0u;
        dev->temp_rate_rise_mask[ic] = 0u;
    }

    for(uint8_t ic = 0u; ic < NSMBS; ic++)
    {
        uint32_t read_updated_mask = 0u;
        if((ic < ic_count) && (ic < ADBMS6830_MAX_TRACKED_ICS))
        {
            read_updated_mask = dev->smb.last_temp_updated_mask[ic] & ((1UL << NTEMPS) - 1UL);
        }

        for(uint8_t sensor = 0u; sensor < NTEMPS; sensor++)
        {
            uint32_t bit = (uint32_t)(1UL << sensor);
            bool has_capture = (dev->smb.temp_capture_tick_valid_mask[ic] & bit) != 0u;
            bool updated_this_scan = ((read_updated_mask & bit) != 0u) && has_capture &&
                (((dev->temp_seen_mask[ic] & bit) == 0u) ||
                 (dev->temp_sample_generation_consumed[ic][sensor] !=
                  dev->smb.temp_sample_generation[ic][sensor]));
            bool usable = false;
            bool bad_reading = false;

            if(updated_this_scan && (ic < ic_count))
            {
                int16_t deci_c = 0;
                int16_t raw = smb_ics[ic].temp.raw[sensor];
                thermistor_status_t thermistor_status = THERMISTOR_STATUS_NUMERIC_FAULT;
                bool had_previous = dev->temp_sensor_valid[ic][sensor];
                int16_t previous_deci_c = dev->temp_deci_c[ic][sensor];
                uint32_t previous_tick = dev->temp_last_update_ms[ic][sensor];
                uint32_t sample_tick = dev->smb.temp_capture_tick_ms[ic][sensor];
                dev->temp_seen_mask[ic] |= bit;
                dev->temp_sample_generation_consumed[ic][sensor] =
                    dev->smb.temp_sample_generation[ic][sensor];

                dev->temp_raw_code[ic][sensor] = raw;

                if(accumulator_temp_code_to_deci_c(raw, &deci_c, &thermistor_status))
                {
                    if(had_previous)
                    {
                        uint16_t delta_deci_c = (deci_c >= previous_deci_c) ?
                                                (uint16_t)(deci_c - previous_deci_c) :
                                                (uint16_t)(previous_deci_c - deci_c);
                        uint32_t elapsed_ms = (uint32_t)(sample_tick - previous_tick);

                        if(delta_deci_c >= ACCUMULATOR_TEMP_IMPLAUSIBLE_JUMP_DECI_C)
                        {
                            dev->temp_jump_mask[ic] |= bit;
                            jump_count++;
                        }

                        if((elapsed_ms > 0u) && (deci_c > previous_deci_c))
                        {
                            uint32_t rate = ((uint32_t)delta_deci_c * 1000u) / elapsed_ms;
                            if(rate > (uint32_t)INT16_MAX)
                            {
                                rate = (uint32_t)INT16_MAX;
                            }
                            if((int16_t)rate > max_rate_deci_c_per_s)
                            {
                                max_rate_deci_c_per_s = (int16_t)rate;
                                max_rate_seg = ic;
                                max_rate_sensor = sensor;
                            }
                            if(rate >= ACCUMULATOR_TEMP_RATE_WARN_DECI_C_PER_S)
                            {
                                dev->temp_rate_rise_mask[ic] |= bit;
                                rate_rise_count++;
                            }
                        }
                    }

                    if(((dev->temp_filter_valid_mask[ic] & bit) == 0u) ||
                       ((uint32_t)(sample_tick - previous_tick) > ACCUMULATOR_TEMP_REVISIT_TIMEOUT_MS))
                    {
                        dev->temp_filtered_deci_c[ic][sensor] = deci_c;
                        dev->temp_filter_valid_mask[ic] |= bit;
                    }
                    else
                    {
                        dev->temp_filtered_deci_c[ic][sensor] =
                            accumulator_iir_deci_c(dev->temp_filtered_deci_c[ic][sensor], deci_c,
                                                   (uint32_t)(sample_tick - previous_tick));
                    }

                    dev->temp_deci_c[ic][sensor] = deci_c;
                    dev->temp_sensor_valid[ic][sensor] = true;
                    dev->temp_last_update_ms[ic][sensor] = sample_tick;
                    dev->temp_consecutive_misses[ic][sensor] = 0u;
                    dev->temp_failed_visits[ic][sensor] = 0u;
                    dev->temp_sample_status[ic][sensor] = (uint8_t)thermistor_status;
                    dev->updated_temp_mask[ic] |= bit;
                    updated_count++;
                }
                else
                {
                    bad_reading = true;
                    if(!had_previous || ((dev->temp_failed_visits[ic][sensor] + 1u) >=
                                         ACCUMULATOR_TEMP_FAILED_VISIT_LIMIT))
                    {
                        dev->temp_sensor_valid[ic][sensor] = false;
                        dev->temp_filter_valid_mask[ic] &= ~bit;
                    }
                    dev->temp_sample_status[ic][sensor] = (uint8_t)thermistor_status;
                }
            }
            const bool open = dev->temp_sample_status[ic][sensor] == THERMISTOR_STATUS_OPEN_CIRCUIT;
            const bool shorted = dev->temp_sample_status[ic][sensor] == THERMISTOR_STATUS_SHORT_CIRCUIT;
            if(new_visit && ((dev->smb.temp_scheduled_mask[ic] & bit) != 0u) &&
               (!updated_this_scan || bad_reading || !dev->temp_sensor_valid[ic][sensor]))
            {
                if(dev->temp_failed_visits[ic][sensor] < UINT8_MAX)
                {
                    dev->temp_failed_visits[ic][sensor]++;
                }
                /* A diagnosed circuit failure cannot be resolved by blocking
                 * the other mux positions. Keep visiting it each sweep. */
                if(dev->temp_failed_visits[ic][sensor] < ACCUMULATOR_TEMP_FAILED_VISIT_LIMIT &&
                   !(AMS_VEHICLE_60S && (open || shorted)))
                {
                    dev->smb.temp_repeat_visit = true;
                }
            }
            dev->temp_consecutive_misses[ic][sensor] = dev->temp_failed_visits[ic][sensor];

            if(((dev->temp_seen_mask[ic] & bit) != 0u) && !dev->temp_sensor_valid[ic][sensor])
            {
                dev->invalid_temp_mask[ic] |= bit;
                invalid_count++;
            }
            if(!dev->temp_sensor_valid[ic][sensor] || AMS_VEHICLE_60S)
            {
                if(open)
                {
                    dev->temp_open_mask[ic] |= bit;
                    open_count++;
                }
                else if(shorted)
                {
                    dev->temp_short_mask[ic] |= bit;
                    short_count++;
                }
            }

            uint32_t sensor_age = ((dev->temp_seen_mask[ic] & bit) != 0u) ?
                (uint32_t)(now - dev->temp_last_update_ms[ic][sensor]) : UINT32_MAX;
#if !AMS_VEHICLE_60S
            if(sensor_age > oldest_age) oldest_age = sensor_age;
#endif

            if(dev->temp_sensor_valid[ic][sensor])
            {
                uint32_t age_ms = (uint32_t)(now - dev->temp_last_update_ms[ic][sensor]);

                usable = ams_temperature_age_fresh(age_ms, 0u) &&
                         (dev->temp_failed_visits[ic][sensor] <
                          ACCUMULATOR_TEMP_FAILED_VISIT_LIMIT);

                if(usable)
                {
                    int16_t deci_c = dev->temp_deci_c[ic][sensor];
                    dev->usable_temp_mask[ic] |= bit;
                    usable_count++;
#if AMS_VEHICLE_60S
                    if(sensor_age > oldest_age) oldest_age = sensor_age;
#endif
                    sum_deci_c += deci_c;

                    if(deci_c > max_deci_c)
                    {
                        max_deci_c = deci_c;
                        max_seg = ic;
                        max_sensor = sensor;
                    }
                    if(deci_c < min_deci_c)
                    {
                        min_deci_c = deci_c;
                        min_seg = ic;
                        min_sensor = sensor;
                    }

                    if((dev->temp_filter_valid_mask[ic] & bit) != 0u)
                    {
                        int16_t filt = dev->temp_filtered_deci_c[ic][sensor];
                        filtered_sum_deci_c += filt;
                        filtered_count++;
                        if(filt > filtered_max_deci_c)
                        {
                            filtered_max_deci_c = filt;
                        }
                        if(filt < filtered_min_deci_c)
                        {
                            filtered_min_deci_c = filt;
                        }
                    }
                }
            }

            if(!usable)
            {
                dev->stale_temp_mask[ic] |= bit;
                stale_count++;
            }
        }
    }

    dev->updated_temp_count = updated_count;
    dev->temp_oldest_required_age_ms = oldest_age;
    dev->temp_stats_tick = now;
    if(!dev->temp_sweep_started && updated_count != 0u)
    {
        uint32_t first_age = 0u;
        for(uint8_t ic = 0u; ic < NSMBS; ic++)
            for(uint8_t sensor = 0u; sensor < NTEMPS; sensor++)
                if((dev->updated_temp_mask[ic] & (1UL << sensor)) != 0u)
                {
                    uint32_t age = now - dev->temp_last_update_ms[ic][sensor];
                    if(age > first_age) first_age = age;
                }
        dev->temp_sweep_start_tick = now - first_age;
        dev->temp_sweep_started = true;
    }
    bool sweep_complete = (ic_count == NSMBS);
    for(uint8_t ic = 0u; ic < NSMBS; ic++)
    {
        dev->temp_sweep_seen_mask[ic] |= dev->updated_temp_mask[ic];
        sweep_complete = sweep_complete &&
            (dev->temp_sweep_seen_mask[ic] == ((1UL << NTEMPS) - 1UL));
    }
    if(sweep_complete && usable_count == expected_count)
    {
        dev->temp_last_sweep_span_ms = now - dev->temp_sweep_start_tick;
        dev->temp_last_sweep_tick = now;
        if(dev->temp_sweep_count != UINT32_MAX) dev->temp_sweep_count++;
        memset(dev->temp_sweep_seen_mask, 0, sizeof(dev->temp_sweep_seen_mask));
        dev->temp_sweep_started = false;
    }
    dev->usable_temp_count = usable_count;
    dev->stale_temp_count = stale_count;
    dev->invalid_temp_count = invalid_count;
    dev->temp_open_count = open_count;
    dev->temp_short_count = short_count;
    dev->temp_jump_count = jump_count;
    dev->temp_rate_rise_count = rate_rise_count;
    dev->temp_max_rate_deci_c_per_s = max_rate_deci_c_per_s;
    dev->temp_max_rate_seg = max_rate_seg;
    dev->temp_max_rate_sensor = max_rate_sensor;
    dev->valid_temp_count = usable_count;
    dev->temp_full_updated = (expected_count > 0u) && (updated_count == expected_count);
    dev->temp_full_usable = (expected_count > 0u) && (usable_count == expected_count);

    bool startup_coverage = dev->temp_full_usable;
#if AMS_VEHICLE_60S
    startup_coverage = (ic_count == NSMBS);
    for(uint8_t ic = 0u; ic < NSMBS; ic++)
    {
        startup_coverage = startup_coverage &&
            (dev->temp_seen_mask[ic] == ((1UL << NTEMPS) - 1UL)) &&
            ams_temperature_coverage_ok(dev->usable_temp_mask[ic]);
    }
#endif
    if(startup_coverage)
    {
        dev->temp_startup_scan_complete = true;
    }

    if(usable_count > 0u)
    {
        dev->max_temp_deci_c = max_deci_c;
        dev->min_temp_deci_c = min_deci_c;
        dev->max_temp_seg = max_seg;
        dev->max_temp_sensor = max_sensor;
        dev->min_temp_seg = min_seg;
        dev->min_temp_sensor = min_sensor;
        dev->max_temp = (float)max_deci_c / 10.0f;
        dev->avg_temp = ((float)sum_deci_c / 10.0f) / (float)usable_count;
    }
    else
    {
        dev->max_temp_deci_c = 0;
        dev->min_temp_deci_c = 0;
        dev->max_temp_seg = 0u;
        dev->max_temp_sensor = 0u;
        dev->min_temp_seg = 0u;
        dev->min_temp_sensor = 0u;
        dev->max_temp = 0.0f;
        dev->avg_temp = 0.0f;
    }

    if(filtered_count > 0u)
    {
        dev->filtered_max_temp_deci_c = filtered_max_deci_c;
        dev->filtered_min_temp_deci_c = filtered_min_deci_c;
        dev->filtered_avg_temp_deci_c = (int16_t)(filtered_sum_deci_c / (int32_t)filtered_count);
    }
    else
    {
        dev->filtered_max_temp_deci_c = 0;
        dev->filtered_min_temp_deci_c = 0;
        dev->filtered_avg_temp_deci_c = 0;
    }
}
