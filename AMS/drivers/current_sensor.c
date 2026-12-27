/*
 * current_sensor.c
 *
 *  Created on: Mar 3th, 2024
 *      Author: Mahad Faisal* (current implementation, 2026)
 *      First version by: Justin Nguyen
 */

#include "drivers/current_sensor.h"
#include "board/stm32f767z.h"
#include "config/ams_build_profile.h"
#include "shared/diag/chip_supply.h"
#include "drivers/current_stream.h"
#include <math.h>

#define CURRENT_ADC_NOMINAL_VREF_V              3.3f
#define CURRENT_SENSOR_NOMINAL_SUPPLY_V         5.0f
#define CURRENT_ADC_MAX_COUNT                   4095.0f
#define CURRENT_ADC_TIMEOUT_MS                  5u
/* AMS_TEST_RELAXED: one reading is the average of this many samples per channel,
 * about 1.5 ms of every 20. */
#define CURRENT_SENSOR_BURST                    48u
#define CURRENT_SENSOR_BURST_MAX_FAILED         3u
/* About 5 A from the mean counts as noise. */
#define CURRENT_OUTLIER_COUNTS_50A              150u
#define CURRENT_OUTLIER_COUNTS_800A             10u

#define DHAB_NOMINAL_OFFSET_V                   2.5f
#define DHAB_CH_50A_SENS_V_PER_A_AT_5V          0.040f
#define DHAB_CH_800A_SENS_V_PER_A_AT_5V         0.0025f

#define SENSOR_DIVIDER_TOP_OHM                  100000.0f
#define SENSOR_DIVIDER_BOTTOM_OHM               150000.0f
#define SENSOR_DIVIDER_GAIN                     (SENSOR_DIVIDER_BOTTOM_OHM / (SENSOR_DIVIDER_TOP_OHM + SENSOR_DIVIDER_BOTTOM_OHM))

#define CURRENT_ADC_IMPLAUS_LOW_COUNT           100u
#define CURRENT_ADC_IMPLAUS_HIGH_COUNT          3800u

#define DHAB_SENSOR_VALID_MIN_V                 0.20f
#define DHAB_SENSOR_VALID_MAX_V                 4.80f
#define DHAB_SENSOR_CLAMP_LOW_V                 0.30f
#define DHAB_SENSOR_CLAMP_HIGH_V                4.70f

#define CURRENT_CHANNEL_COMPARE_MIN_A           10.0f
#define CURRENT_CHANNEL_AGREE_PCT               0.15f
/* Below CURRENT_CHANNEL_COMPARE_MIN_A the 800 A channel is mostly offset error,
 * but a dead 50 A channel also reads near zero there. */
#define CURRENT_CHANNEL_AGREE_NEAR_ZERO_A       25.0f
/* 50 A channel at its end: the 800 A channel must show at least this. */
#define CURRENT_CHANNEL_800A_MIN_WHEN_FULL_A    20.0f

#define CURRENT_ZERO_CAPTURE_MAX_50A_A          5.0f
#define CURRENT_ZERO_CAPTURE_MAX_800A_A         25.0f
#define CURRENT_ZERO_OFFSET_MAX_50A_A           5.0f
#define CURRENT_ZERO_OFFSET_MAX_800A_A          25.0f

#define CURRENT_50A_DEADBAND_A                  0.25f
#define CURRENT_800A_DEADBAND_A                 2.0f
#define CURRENT_FILTER_ALPHA                    0.25f

#define CURRENT_ADC_VREF_MIN_V                  2.8f
#define CURRENT_ADC_VREF_MAX_V                  3.6f
#define CURRENT_SENSOR_SUPPLY_MIN_V             4.5f
#define CURRENT_SENSOR_SUPPLY_MAX_V             5.5f

#define CURRENT_CAL_TEMP_MIN_DECI_C             (-400)
#define CURRENT_CAL_TEMP_MAX_DECI_C             1200
#define CURRENT_CAL_CONFIDENT_50A_UNCERTAINTY_MA 500u
#define CURRENT_CAL_CONFIDENT_800A_UNCERTAINTY_MA 5000u

_Static_assert(sizeof(current_sensor_calibration_record_t) ==
               CURRENT_SENSOR_CALIBRATION_RECORD_SIZE,
               "current calibration record layout changed");

/*
 * Design-file mapping:
 * - C_SENSE_L is buffered outward to the BSPD Hall-effect sensor input.
 * - BSPD math uses V = I * 0.04 + 2.5, which is the DHAB CH1 / +/-50 A
 *   output.
 * Therefore C_SENSE_L is the 50 A channel and C_SENSE_H is the 800 A
 * channel. Keep the macro explicit so a physical harness mismatch can still
 * be corrected quickly after continuity/bench checks.
 */
#define CURRENT_SENSOR_50A_CHANNEL_IS_HIGH 0u

static bool finite_in_range(float value, float min_value, float max_value)
{
    return isfinite(value) && (value >= min_value) && (value <= max_value);
}

static uint32_t current_cal_crc32_byte(uint32_t crc, uint8_t value)
{
    crc ^= value;
    for(uint8_t bit = 0u; bit < 8u; bit++)
    {
        uint32_t mask = 0u - (crc & 1u);
        crc = (crc >> 1u) ^ (0xEDB88320u & mask);
    }
    return crc;
}

static uint32_t current_cal_crc32_u16(uint32_t crc, uint16_t value)
{
    crc = current_cal_crc32_byte(crc, (uint8_t)(value & 0xFFu));
    return current_cal_crc32_byte(crc, (uint8_t)(value >> 8u));
}

static uint32_t current_cal_crc32_u32(uint32_t crc, uint32_t value)
{
    for(uint8_t byte = 0u; byte < 4u; byte++)
    {
        crc = current_cal_crc32_byte(
            crc, (uint8_t)(value >> (8u * byte)));
    }
    return crc;
}

static uint32_t current_cal_record_crc(
    const current_sensor_calibration_record_t *record)
{
    if(record == NULL)
    {
        return 0u;
    }

    uint32_t crc = UINT32_MAX;
    crc = current_cal_crc32_u32(crc, record->magic);
    crc = current_cal_crc32_u16(crc, record->schema);
    crc = current_cal_crc32_u16(crc, record->size);
    crc = current_cal_crc32_u32(crc, record->calibration_id);
    crc = current_cal_crc32_u32(crc, record->capture_time_s);
    crc = current_cal_crc32_u32(crc,
                                (uint32_t)record->zero_offset_50a_mA);
    crc = current_cal_crc32_u32(crc,
                                (uint32_t)record->zero_offset_800a_mA);
    crc = current_cal_crc32_u32(crc, record->adc_vref_uV);
    crc = current_cal_crc32_u32(crc, record->sensor_supply_uV);
    crc = current_cal_crc32_u16(
        crc, (uint16_t)record->calibration_temp_deci_c);
    crc = current_cal_crc32_u16(crc, record->uncertainty_50a_mA);
    crc = current_cal_crc32_u16(crc, record->uncertainty_800a_mA);
    crc = current_cal_crc32_u16(crc, record->reserved);
    return ~crc;
}

static void current_sensor_clear_calibration_provenance(current_sensor_t *dev)
{
    if(dev == NULL)
    {
        return;
    }

    dev->calibration_loaded_from_record = false;
    dev->calibration_id = 0u;
    dev->calibration_capture_time_s = CURRENT_SENSOR_CALIBRATION_TIME_UNKNOWN;
    dev->calibration_temp_deci_c = 0;
    dev->calibration_uncertainty_50a_mA =
        CURRENT_SENSOR_CALIBRATION_UNCERTAINTY_UNKNOWN;
    dev->calibration_uncertainty_800a_mA =
        CURRENT_SENSOR_CALIBRATION_UNCERTAINTY_UNKNOWN;
}

static void current_sensor_mark_calibration_changed(current_sensor_t *dev)
{
    if(dev == NULL)
    {
        return;
    }

    /* A value converted under the previous references/offsets is stale even
     * when its ADC counts are fresh. The owner must run conversion again
     * before publishing current as valid. */
    dev->current_valid = false;
    dev->selected_range = CURRENT_SENSOR_RANGE_UNKNOWN;
    dev->reason = CURRENT_SENSOR_REASON_CALIBRATION_CHANGED;
    dev->filter_initialized = false;
}

static bool current_sensor_live_zero_for_record(
    const current_sensor_t *dev,
    const current_sensor_calibration_record_t *record,
    float *live_50a_A,
    float *live_800a_A)
{
    if((dev == NULL) || (record == NULL) || (live_50a_A == NULL) ||
       (live_800a_A == NULL) || !dev->last_read_ok ||
       !dev->count_high_fresh || !dev->count_low_fresh ||
       (dev->count_high < CURRENT_ADC_IMPLAUS_LOW_COUNT) ||
       (dev->count_high > CURRENT_ADC_IMPLAUS_HIGH_COUNT) ||
       (dev->count_low < CURRENT_ADC_IMPLAUS_LOW_COUNT) ||
       (dev->count_low > CURRENT_ADC_IMPLAUS_HIGH_COUNT))
    {
        return false;
    }

    float adc_vref_v = (float)record->adc_vref_uV / 1000000.0f;
    float sensor_supply_v = (float)record->sensor_supply_uV / 1000000.0f;
    float sensor_low_v =
        (((float)dev->count_low * adc_vref_v) / CURRENT_ADC_MAX_COUNT) /
        SENSOR_DIVIDER_GAIN;
    float sensor_high_v =
        (((float)dev->count_high * adc_vref_v) / CURRENT_ADC_MAX_COUNT) /
        SENSOR_DIVIDER_GAIN;

    if(!finite_in_range(sensor_low_v,
                        DHAB_SENSOR_VALID_MIN_V,
                        DHAB_SENSOR_VALID_MAX_V) ||
       !finite_in_range(sensor_high_v,
                        DHAB_SENSOR_VALID_MIN_V,
                        DHAB_SENSOR_VALID_MAX_V))
    {
        return false;
    }

    float offset_v = sensor_supply_v * 0.5f;
    float sensitivity_50a = DHAB_CH_50A_SENS_V_PER_A_AT_5V *
                            (sensor_supply_v /
                             CURRENT_SENSOR_NOMINAL_SUPPLY_V);
    float sensitivity_800a = DHAB_CH_800A_SENS_V_PER_A_AT_5V *
                             (sensor_supply_v /
                              CURRENT_SENSOR_NOMINAL_SUPPLY_V);
    if(!finite_in_range(sensitivity_50a, 0.001f, 1.0f) ||
       !finite_in_range(sensitivity_800a, 0.0001f, 1.0f))
    {
        return false;
    }

#if CURRENT_SENSOR_50A_CHANNEL_IS_HIGH
    float sensor_50a_v = sensor_high_v;
    float sensor_800a_v = sensor_low_v;
#else
    float sensor_50a_v = sensor_low_v;
    float sensor_800a_v = sensor_high_v;
#endif

    *live_50a_A = (sensor_50a_v - offset_v) / sensitivity_50a;
    *live_800a_A = (sensor_800a_v - offset_v) / sensitivity_800a;
    return finite_in_range(*live_50a_A,
                           -CURRENT_ZERO_CAPTURE_MAX_50A_A,
                           CURRENT_ZERO_CAPTURE_MAX_50A_A) &&
           finite_in_range(*live_800a_A,
                           -CURRENT_ZERO_CAPTURE_MAX_800A_A,
                           CURRENT_ZERO_CAPTURE_MAX_800A_A);
}

static bool current_sensor_record_matches_live_zero(
    const current_sensor_t *dev,
    const current_sensor_calibration_record_t *record)
{
    if((dev == NULL) || (record == NULL))
    {
        return false;
    }

    float live_50a_A = 0.0f;
    float live_800a_A = 0.0f;
    if(!current_sensor_live_zero_for_record(dev,
                                            record,
                                            &live_50a_A,
                                            &live_800a_A))
    {
        return false;
    }

    float stored_50a_A = (float)record->zero_offset_50a_mA / 1000.0f;
    float stored_800a_A = (float)record->zero_offset_800a_mA / 1000.0f;
    float tolerance_50a_A =
        (float)record->uncertainty_50a_mA / 1000.0f;
    float tolerance_800a_A =
        (float)record->uncertainty_800a_mA / 1000.0f;

    /* Never claim sub-resolution agreement, and never let an intentionally
     * low-confidence record enlarge the restore window beyond the confidence
     * policy. A record may remain structurally valid for diagnostics while
     * still being refused for live use. */
    if(tolerance_50a_A < CURRENT_50A_DEADBAND_A)
    {
        tolerance_50a_A = CURRENT_50A_DEADBAND_A;
    }
    if(tolerance_800a_A < CURRENT_800A_DEADBAND_A)
    {
        tolerance_800a_A = CURRENT_800A_DEADBAND_A;
    }
    if(tolerance_50a_A >
       ((float)CURRENT_CAL_CONFIDENT_50A_UNCERTAINTY_MA / 1000.0f))
    {
        tolerance_50a_A =
            (float)CURRENT_CAL_CONFIDENT_50A_UNCERTAINTY_MA / 1000.0f;
    }
    if(tolerance_800a_A >
       ((float)CURRENT_CAL_CONFIDENT_800A_UNCERTAINTY_MA / 1000.0f))
    {
        tolerance_800a_A =
            (float)CURRENT_CAL_CONFIDENT_800A_UNCERTAINTY_MA / 1000.0f;
    }

    return fabsf(live_50a_A - stored_50a_A) <= tolerance_50a_A &&
           fabsf(live_800a_A - stored_800a_A) <= tolerance_800a_A;
}

static float current_sensor_adc_count_to_voltage(const current_sensor_t *dev, uint16_t count)
{
    float adc_vref = CURRENT_ADC_NOMINAL_VREF_V;

    if((dev != NULL) && finite_in_range(dev->adc_vref_v, CURRENT_ADC_VREF_MIN_V, CURRENT_ADC_VREF_MAX_V))
    {
        adc_vref = dev->adc_vref_v;
    }

    return ((float)count * adc_vref) / CURRENT_ADC_MAX_COUNT;
}

static float current_sensor_adc_voltage_to_sensor_voltage(float adc_voltage)
{
    return adc_voltage / SENSOR_DIVIDER_GAIN;
}

static float current_sensor_supply_v(const current_sensor_t *dev)
{
    if((dev != NULL) && finite_in_range(dev->sensor_supply_v,
                                        CURRENT_SENSOR_SUPPLY_MIN_V,
                                        CURRENT_SENSOR_SUPPLY_MAX_V))
    {
        return dev->sensor_supply_v;
    }

    return CURRENT_SENSOR_NOMINAL_SUPPLY_V;
}

static float current_sensor_offset_voltage(const current_sensor_t *dev)
{
    return current_sensor_supply_v(dev) * 0.5f;
}

static float current_sensor_scaled_sensitivity(const current_sensor_t *dev, float sensitivity_at_5v)
{
    return sensitivity_at_5v * (current_sensor_supply_v(dev) / CURRENT_SENSOR_NOMINAL_SUPPLY_V);
}

static float current_sensor_voltage_to_current(const current_sensor_t *dev,
                                               float sensor_voltage,
                                               float sensitivity_v_per_a_at_5v)
{
    float sensitivity = current_sensor_scaled_sensitivity(dev, sensitivity_v_per_a_at_5v);

    if((sensitivity <= 0.0f) || !isfinite(sensitivity))
    {
        return 0.0f;
    }

    return (sensor_voltage - current_sensor_offset_voltage(dev)) / sensitivity;
}

static float current_sensor_apply_deadband(float current_a, float deadband_a)
{
    if(!isfinite(current_a))
    {
        return current_a;
    }

    return (fabsf(current_a) < deadband_a) ? 0.0f : current_a;
}

static float current_sensor_filter(float previous, float sample)
{
    return previous + (CURRENT_FILTER_ALPHA * (sample - previous));
}

static bool current_sensor_adc_count_implausible(uint16_t count)
{
    return (count < CURRENT_ADC_IMPLAUS_LOW_COUNT) ||
           (count > CURRENT_ADC_IMPLAUS_HIGH_COUNT);
}

static bool current_sensor_voltage_outside_sensor_range(float sensor_voltage)
{
    return (sensor_voltage < DHAB_SENSOR_VALID_MIN_V) ||
           (sensor_voltage > DHAB_SENSOR_VALID_MAX_V) ||
           !isfinite(sensor_voltage);
}

static bool current_sensor_voltage_at_clamp(float sensor_voltage)
{
    return (sensor_voltage <= DHAB_SENSOR_CLAMP_LOW_V) ||
           (sensor_voltage >= DHAB_SENSOR_CLAMP_HIGH_V);
}

static void current_sensor_set_invalid(current_sensor_t *dev, current_sensor_reason_t reason)
{
    if(dev == NULL)
    {
        return;
    }

    dev->current_valid = false;
    dev->selected_range = CURRENT_SENSOR_RANGE_UNKNOWN;
    dev->reason = reason;
}

static bool current_sensor_offsets_usable(const current_sensor_t *dev)
{
    if((dev == NULL) || !dev->zero_calibrated)
    {
        return false;
    }

    return finite_in_range(dev->zero_offset_50a,
                           -CURRENT_ZERO_OFFSET_MAX_50A_A,
                           CURRENT_ZERO_OFFSET_MAX_50A_A) &&
           finite_in_range(dev->zero_offset_800a,
                           -CURRENT_ZERO_OFFSET_MAX_800A_A,
                           CURRENT_ZERO_OFFSET_MAX_800A_A);
}

static void current_sensor_update_filter(current_sensor_t *dev)
{
    if(dev == NULL)
    {
        return;
    }

    if(!dev->filter_initialized)
    {
        dev->current_50a_filtered = dev->current_50a;
        dev->current_800a_filtered = dev->current_800a;
        dev->current_filtered = dev->current;
        dev->filter_initialized = true;
        return;
    }

    dev->current_50a_filtered = current_sensor_filter(dev->current_50a_filtered, dev->current_50a);
    dev->current_800a_filtered = current_sensor_filter(dev->current_800a_filtered, dev->current_800a);
    dev->current_filtered = current_sensor_filter(dev->current_filtered, dev->current);
}

const char *current_sensor_reason_str(current_sensor_reason_t reason)
{
    switch(reason)
    {
        case CURRENT_SENSOR_REASON_OK:                return "ok";
        case CURRENT_SENSOR_REASON_NULL:              return "null";
        case CURRENT_SENSOR_REASON_ADC_READ:          return "adc_read";
        case CURRENT_SENSOR_REASON_ADC_IMPLAUSIBLE:   return "adc_implausible";
        case CURRENT_SENSOR_REASON_SENSOR_SATURATION: return "sensor_saturation";
        case CURRENT_SENSOR_REASON_CHANNEL_MISMATCH:  return "channel_mismatch";
        case CURRENT_SENSOR_REASON_NOT_MAPPED:        return "not_mapped";
        case CURRENT_SENSOR_REASON_ZERO_CAL_REJECTED: return "zero_cal_rejected";
        case CURRENT_SENSOR_REASON_CALIBRATION_CHANGED:
                                                        return "calibration_changed";
        default:                                      return "unknown";
    }
}

const char *current_sensor_range_str(current_sensor_range_t range)
{
    switch(range)
    {
        case CURRENT_SENSOR_RANGE_50A:     return "50A";
        case CURRENT_SENSOR_RANGE_800A:    return "800A";
        case CURRENT_SENSOR_RANGE_UNKNOWN:
        default:                           return "unknown";
    }
}

void current_sensor_set_reference_voltages(current_sensor_t *dev,
                                           float adc_vref_v,
                                           float sensor_supply_v)
{
    bool changed = false;

    if(dev == NULL)
    {
        return;
    }

    if(finite_in_range(adc_vref_v, CURRENT_ADC_VREF_MIN_V, CURRENT_ADC_VREF_MAX_V))
    {
        changed = changed || (dev->adc_vref_v != adc_vref_v);
        dev->adc_vref_v = adc_vref_v;
    }

    if(finite_in_range(sensor_supply_v, CURRENT_SENSOR_SUPPLY_MIN_V, CURRENT_SENSOR_SUPPLY_MAX_V))
    {
        changed = changed || (dev->sensor_supply_v != sensor_supply_v);
        dev->sensor_supply_v = sensor_supply_v;
    }

    /* Offsets are expressed in amperes using these references. Changing a
     * reference after capture invalidates the calibration rather than silently
     * applying an offset derived under a different scale. */
    if(changed && dev->zero_calibrated)
    {
        dev->zero_offset_50a = 0.0f;
        dev->zero_offset_800a = 0.0f;
        dev->zero_calibrated = false;
        dev->filter_initialized = false;
        current_sensor_clear_calibration_provenance(dev);
    }
    if(changed)
    {
        current_sensor_mark_calibration_changed(dev);
    }
}

void current_sensor_init(current_sensor_t *dev,
                         ADC_HandleTypeDef *hadc_low,
                         ADC_HandleTypeDef *hadc_high,
                         uint32_t channel_low,
                         uint32_t channel_high)
{
    if(dev == NULL)
    {
        return;
    }

    dev->hadc_low = hadc_low;
    dev->hadc_high = hadc_high;
    dev->channel_low = channel_low;
    dev->channel_high = channel_high;
    dev->voltage_high = 0.0f;
    dev->voltage_low = 0.0f;
    dev->sensor_voltage_high = 0.0f;
    dev->sensor_voltage_low = 0.0f;
    dev->current_low = 0.0f;
    dev->current_high = 0.0f;
    dev->current_50a = 0.0f;
    dev->current_800a = 0.0f;
    dev->current_50a_raw = 0.0f;
    dev->current_800a_raw = 0.0f;
    dev->current_50a_filtered = 0.0f;
    dev->current_800a_filtered = 0.0f;
    dev->current_filtered = 0.0f;
    dev->filter_initialized = false;
    dev->zero_offset_50a = 0.0f;
    dev->zero_offset_800a = 0.0f;
    dev->zero_calibrated = false;
    dev->zero_cal_count = 0u;
    current_sensor_clear_calibration_provenance(dev);
    dev->calibration_restore_count = 0u;
    dev->adc_vref_v = CURRENT_ADC_NOMINAL_VREF_V;
    dev->sensor_supply_v = CURRENT_SENSOR_NOMINAL_SUPPLY_V;
    dev->current = 0.0f;
    dev->count_high = 0u;
    dev->count_low = 0u;
    dev->count_high_fresh = false;
    dev->count_low_fresh = false;
    dev->last_read_ok = false;
    dev->current_valid = false;
    dev->selected_range = CURRENT_SENSOR_RANGE_UNKNOWN;
    dev->reason = CURRENT_SENSOR_REASON_ADC_READ;
}

float current_sensor_convert(current_sensor_t *dev)
{
    float sensor_voltage_50a;
    float sensor_voltage_800a;
    float agreement_limit;
    current_sensor_range_t previous_range;
    float low_range_limit;

    if(dev == NULL)
    {
        return 0.0f;
    }

    previous_range = dev->selected_range;

    if((!dev->last_read_ok) ||
       (!dev->count_high_fresh) ||
       (!dev->count_low_fresh))
    {
        current_sensor_set_invalid(dev, CURRENT_SENSOR_REASON_ADC_READ);
        return dev->current;
    }

    dev->voltage_low  = current_sensor_adc_count_to_voltage(dev, dev->count_low);
    dev->voltage_high = current_sensor_adc_count_to_voltage(dev, dev->count_high);

    /*
     * AMS Rev3.1 conditions both DHAB current sensor outputs with a
     * 100k/150k divider before the STM32 ADC, scaling the sensor's 0..5 V
     * output range to roughly 0..3 V at the MCU. Undo that divider before
     * applying the DHAB offset/sensitivity math.
     */
    dev->sensor_voltage_low = current_sensor_adc_voltage_to_sensor_voltage(dev->voltage_low);
    dev->sensor_voltage_high = current_sensor_adc_voltage_to_sensor_voltage(dev->voltage_high);

    if(current_sensor_adc_count_implausible(dev->count_low) ||
       current_sensor_adc_count_implausible(dev->count_high))
    {
        current_sensor_set_invalid(dev, CURRENT_SENSOR_REASON_ADC_IMPLAUSIBLE);
        return dev->current;
    }

    if(current_sensor_voltage_outside_sensor_range(dev->sensor_voltage_low) ||
       current_sensor_voltage_outside_sensor_range(dev->sensor_voltage_high))
    {
        current_sensor_set_invalid(dev, CURRENT_SENSOR_REASON_ADC_IMPLAUSIBLE);
        return dev->current;
    }

#if CURRENT_SENSOR_50A_CHANNEL_IS_HIGH
    sensor_voltage_50a = dev->sensor_voltage_high;
    sensor_voltage_800a = dev->sensor_voltage_low;
#else
    sensor_voltage_50a = dev->sensor_voltage_low;
    sensor_voltage_800a = dev->sensor_voltage_high;
#endif

    dev->current_50a_raw = current_sensor_voltage_to_current(dev,
                                                             sensor_voltage_50a,
                                                             DHAB_CH_50A_SENS_V_PER_A_AT_5V);
    dev->current_800a_raw = current_sensor_voltage_to_current(dev,
                                                              sensor_voltage_800a,
                                                              DHAB_CH_800A_SENS_V_PER_A_AT_5V);

    dev->current_50a = dev->current_50a_raw;
    dev->current_800a = dev->current_800a_raw;

    if(current_sensor_offsets_usable(dev))
    {
        dev->current_50a -= dev->zero_offset_50a;
        dev->current_800a -= dev->zero_offset_800a;
    }

#if AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW || AMS_ECU_CAN_BENCH || AMS_VEHICLE_60S
    /* The fitted 60S pack's DHAB voltage rises with current into the pack.
     * Convert both ranges to discharge-positive after subtracting native offsets. */
    dev->current_50a = -dev->current_50a;
    dev->current_800a = -dev->current_800a;
#endif

    dev->current_50a = current_sensor_apply_deadband(dev->current_50a, CURRENT_50A_DEADBAND_A);
    dev->current_800a = current_sensor_apply_deadband(dev->current_800a, CURRENT_800A_DEADBAND_A);

#if CURRENT_SENSOR_50A_CHANNEL_IS_HIGH
    dev->current_high = dev->current_50a;
    dev->current_low = dev->current_800a;
#else
    dev->current_high = dev->current_800a;
    dev->current_low = dev->current_50a;
#endif

    low_range_limit = (previous_range == CURRENT_SENSOR_RANGE_800A) ?
                      CURRENT_800A_RETURN_TO_50A_LIMIT_A :
                      CURRENT_50A_USE_LIMIT_A;

    if((fabsf(dev->current_50a) <= low_range_limit) &&
       !current_sensor_voltage_at_clamp(sensor_voltage_50a))
    {
        dev->current = dev->current_50a;
        dev->selected_range = CURRENT_SENSOR_RANGE_50A;

        /* An 800 A channel at its end disagrees with any reading here. */
        {
            agreement_limit = (fabsf(dev->current_50a) >= CURRENT_CHANNEL_COMPARE_MIN_A) ?
                (CURRENT_CHANNEL_AGREE_ABS_A +
                 (CURRENT_CHANNEL_AGREE_PCT * fabsf(dev->current_50a))) :
                CURRENT_CHANNEL_AGREE_NEAR_ZERO_A;

            if(fabsf(dev->current_50a - dev->current_800a) > agreement_limit)
            {
                current_sensor_set_invalid(dev, CURRENT_SENSOR_REASON_CHANNEL_MISMATCH);
                return dev->current;
            }
        }
    }
    else
    {
        if(current_sensor_voltage_at_clamp(sensor_voltage_800a))
        {
            current_sensor_set_invalid(dev, CURRENT_SENSOR_REASON_SENSOR_SATURATION);
            return dev->current;
        }

        if(((dev->current_50a < 0.0f) ? -dev->current_800a : dev->current_800a) <
           CURRENT_CHANNEL_800A_MIN_WHEN_FULL_A)
        {
            current_sensor_set_invalid(dev, CURRENT_SENSOR_REASON_CHANNEL_MISMATCH);
            return dev->current;
        }

        dev->current = dev->current_800a;
        dev->selected_range = CURRENT_SENSOR_RANGE_800A;
    }

    if(!isfinite(dev->current))
    {
        current_sensor_set_invalid(dev, CURRENT_SENSOR_REASON_ADC_IMPLAUSIBLE);
        return dev->current;
    }

    dev->current_valid = true;
    dev->reason = CURRENT_SENSOR_REASON_OK;
    current_sensor_update_filter(dev);
    return dev->current;
}

bool current_sensor_zero_calibrate(current_sensor_t *dev)
{
    float offset_50a;
    float offset_800a;

    if(dev == NULL)
    {
        return false;
    }

    if((!dev->last_read_ok) ||
       (!dev->count_high_fresh) ||
       (!dev->count_low_fresh) ||
       (!dev->current_valid) ||
       (dev->reason != CURRENT_SENSOR_REASON_OK) ||
       !isfinite(dev->current_50a_raw) ||
       !isfinite(dev->current_800a_raw))
    {
        dev->reason = CURRENT_SENSOR_REASON_ZERO_CAL_REJECTED;
        return false;
    }

    offset_50a = dev->current_50a_raw;
    offset_800a = dev->current_800a_raw;

    if((fabsf(offset_50a) > CURRENT_ZERO_CAPTURE_MAX_50A_A) ||
       (fabsf(offset_800a) > CURRENT_ZERO_CAPTURE_MAX_800A_A))
    {
        dev->reason = CURRENT_SENSOR_REASON_ZERO_CAL_REJECTED;
        return false;
    }

    dev->zero_offset_50a = offset_50a;
    dev->zero_offset_800a = offset_800a;
    dev->zero_calibrated = true;
    if(dev->zero_cal_count != UINT32_MAX)
    {
        dev->zero_cal_count++;
    }
    current_sensor_clear_calibration_provenance(dev);
    current_sensor_mark_calibration_changed(dev);
    return true;
}

void current_sensor_zero_clear(current_sensor_t *dev)
{
    if(dev == NULL)
    {
        return;
    }

    dev->zero_offset_50a = 0.0f;
    dev->zero_offset_800a = 0.0f;
    dev->zero_calibrated = false;
    current_sensor_clear_calibration_provenance(dev);
    current_sensor_mark_calibration_changed(dev);
}

bool current_sensor_calibration_record_create(
    const current_sensor_t *dev,
    const current_sensor_calibration_metadata_t *metadata,
    current_sensor_calibration_record_t *record)
{
    if((dev == NULL) || (metadata == NULL) || (record == NULL) ||
       !current_sensor_offsets_usable(dev) ||
       (metadata->calibration_id == 0u) ||
       (metadata->calibration_temp_deci_c < CURRENT_CAL_TEMP_MIN_DECI_C) ||
       (metadata->calibration_temp_deci_c > CURRENT_CAL_TEMP_MAX_DECI_C) ||
       (metadata->uncertainty_50a_mA == 0u) ||
       (metadata->uncertainty_50a_mA ==
        CURRENT_SENSOR_CALIBRATION_UNCERTAINTY_UNKNOWN) ||
       (metadata->uncertainty_800a_mA == 0u) ||
       (metadata->uncertainty_800a_mA ==
        CURRENT_SENSOR_CALIBRATION_UNCERTAINTY_UNKNOWN) ||
       !finite_in_range(dev->adc_vref_v,
                        CURRENT_ADC_VREF_MIN_V,
                        CURRENT_ADC_VREF_MAX_V) ||
       !finite_in_range(dev->sensor_supply_v,
                        CURRENT_SENSOR_SUPPLY_MIN_V,
                        CURRENT_SENSOR_SUPPLY_MAX_V))
    {
        return false;
    }

    current_sensor_calibration_record_t next = {0};
    next.magic = CURRENT_SENSOR_CALIBRATION_MAGIC;
    next.schema = CURRENT_SENSOR_CALIBRATION_SCHEMA;
    next.size = CURRENT_SENSOR_CALIBRATION_RECORD_SIZE;
    next.calibration_id = metadata->calibration_id;
    next.capture_time_s = metadata->capture_time_s;
    next.zero_offset_50a_mA =
        (int32_t)lroundf(dev->zero_offset_50a * 1000.0f);
    next.zero_offset_800a_mA =
        (int32_t)lroundf(dev->zero_offset_800a * 1000.0f);
    next.adc_vref_uV = (uint32_t)lroundf(dev->adc_vref_v * 1000000.0f);
    next.sensor_supply_uV =
        (uint32_t)lroundf(dev->sensor_supply_v * 1000000.0f);
    next.calibration_temp_deci_c = metadata->calibration_temp_deci_c;
    next.uncertainty_50a_mA = metadata->uncertainty_50a_mA;
    next.uncertainty_800a_mA = metadata->uncertainty_800a_mA;
    next.reserved = 0u;
    next.crc32 = current_cal_record_crc(&next);
    *record = next;
    return true;
}

bool current_sensor_calibration_record_valid(
    const current_sensor_calibration_record_t *record)
{
    if((record == NULL) ||
       (record->magic != CURRENT_SENSOR_CALIBRATION_MAGIC) ||
       (record->schema != CURRENT_SENSOR_CALIBRATION_SCHEMA) ||
       (record->size != CURRENT_SENSOR_CALIBRATION_RECORD_SIZE) ||
       (record->calibration_id == 0u) ||
       (record->reserved != 0u) ||
       (record->calibration_temp_deci_c < CURRENT_CAL_TEMP_MIN_DECI_C) ||
       (record->calibration_temp_deci_c > CURRENT_CAL_TEMP_MAX_DECI_C) ||
       (record->uncertainty_50a_mA == 0u) ||
       (record->uncertainty_50a_mA ==
        CURRENT_SENSOR_CALIBRATION_UNCERTAINTY_UNKNOWN) ||
       (record->uncertainty_800a_mA == 0u) ||
       (record->uncertainty_800a_mA ==
        CURRENT_SENSOR_CALIBRATION_UNCERTAINTY_UNKNOWN) ||
       (record->zero_offset_50a_mA <
        -(int32_t)(CURRENT_ZERO_OFFSET_MAX_50A_A * 1000.0f)) ||
       (record->zero_offset_50a_mA >
        (int32_t)(CURRENT_ZERO_OFFSET_MAX_50A_A * 1000.0f)) ||
       (record->zero_offset_800a_mA <
        -(int32_t)(CURRENT_ZERO_OFFSET_MAX_800A_A * 1000.0f)) ||
       (record->zero_offset_800a_mA >
        (int32_t)(CURRENT_ZERO_OFFSET_MAX_800A_A * 1000.0f)) ||
       (record->adc_vref_uV <
        (uint32_t)(CURRENT_ADC_VREF_MIN_V * 1000000.0f)) ||
       (record->adc_vref_uV >
        (uint32_t)(CURRENT_ADC_VREF_MAX_V * 1000000.0f)) ||
       (record->sensor_supply_uV <
        (uint32_t)(CURRENT_SENSOR_SUPPLY_MIN_V * 1000000.0f)) ||
       (record->sensor_supply_uV >
        (uint32_t)(CURRENT_SENSOR_SUPPLY_MAX_V * 1000000.0f)))
    {
        return false;
    }

    return record->crc32 == current_cal_record_crc(record);
}

bool current_sensor_calibration_record_seal(
    current_sensor_calibration_record_t *record)
{
    if(record == NULL)
    {
        return false;
    }
    record->magic = CURRENT_SENSOR_CALIBRATION_MAGIC;
    record->schema = CURRENT_SENSOR_CALIBRATION_SCHEMA;
    record->size = CURRENT_SENSOR_CALIBRATION_RECORD_SIZE;
    record->reserved = 0u;
    record->crc32 = current_cal_record_crc(record);
    return current_sensor_calibration_record_valid(record);
}

#define CURRENT_ZERO_AVERAGE_SPREAD_50A_A 1.0f

bool current_sensor_zero_average_step(current_sensor_zero_average_t *avg,
                                      const current_sensor_t *dev,
                                      uint16_t samples_needed,
                                      current_sensor_calibration_record_t *record)
{
    if((avg == NULL) || (dev == NULL) || (record == NULL) || (samples_needed == 0u))
    {
        return false;
    }
    if(!dev->current_valid || !isfinite(dev->current_50a_raw) ||
       !isfinite(dev->current_800a_raw))
    {
        avg->samples = 0u;
        return false;
    }
    if(avg->samples == 0u)
    {
        avg->sum_50a = 0.0f;
        avg->sum_800a = 0.0f;
        avg->min_50a = dev->current_50a_raw;
        avg->max_50a = dev->current_50a_raw;
    }
    avg->min_50a = fminf(avg->min_50a, dev->current_50a_raw);
    avg->max_50a = fmaxf(avg->max_50a, dev->current_50a_raw);
    avg->sum_50a += dev->current_50a_raw;
    avg->sum_800a += dev->current_800a_raw;
    avg->samples++;
    if((avg->max_50a - avg->min_50a) > CURRENT_ZERO_AVERAGE_SPREAD_50A_A)
    {
        avg->samples = 0u;      /* still moving: start again */
        return false;
    }
    if(avg->samples < samples_needed)
    {
        return false;
    }
    const float zero_50a = avg->sum_50a / (float)avg->samples;
    const float zero_800a = avg->sum_800a / (float)avg->samples;
    avg->samples = 0u;
    if((fabsf(zero_50a) > CURRENT_ZERO_AVERAGE_MAX_50A_A) ||
       (fabsf(zero_800a) > CURRENT_ZERO_AVERAGE_MAX_800A_A))
    {
        return false;
    }
    record->zero_offset_50a_mA = (int32_t)lroundf(zero_50a * 1000.0f);
    record->zero_offset_800a_mA = (int32_t)lroundf(zero_800a * 1000.0f);
    return current_sensor_calibration_record_seal(record);
}

bool current_sensor_calibration_apply(
    current_sensor_t *dev,
    const current_sensor_calibration_record_t *record,
    bool zero_current_proven)
{
    if((dev == NULL) || !zero_current_proven ||
       !current_sensor_calibration_record_valid(record) ||
       !current_sensor_record_matches_live_zero(dev, record))
    {
        if(dev != NULL)
        {
            dev->reason = CURRENT_SENSOR_REASON_ZERO_CAL_REJECTED;
        }
        return false;
    }

    dev->adc_vref_v = (float)record->adc_vref_uV / 1000000.0f;
    dev->sensor_supply_v = (float)record->sensor_supply_uV / 1000000.0f;
    dev->zero_offset_50a =
        (float)record->zero_offset_50a_mA / 1000.0f;
    dev->zero_offset_800a =
        (float)record->zero_offset_800a_mA / 1000.0f;
    dev->zero_calibrated = true;
    dev->calibration_loaded_from_record = true;
    dev->calibration_id = record->calibration_id;
    dev->calibration_capture_time_s = record->capture_time_s;
    dev->calibration_temp_deci_c = record->calibration_temp_deci_c;
    dev->calibration_uncertainty_50a_mA = record->uncertainty_50a_mA;
    dev->calibration_uncertainty_800a_mA = record->uncertainty_800a_mA;
    if(dev->calibration_restore_count != UINT32_MAX)
    {
        dev->calibration_restore_count++;
    }
    current_sensor_mark_calibration_changed(dev);
    return true;
}

bool current_sensor_calibration_confident(const current_sensor_t *dev)
{
    return current_sensor_offsets_usable(dev) &&
           dev->calibration_loaded_from_record &&
           (dev->calibration_id != 0u) &&
           (dev->calibration_capture_time_s !=
            CURRENT_SENSOR_CALIBRATION_TIME_UNKNOWN) &&
           (dev->calibration_temp_deci_c >= CURRENT_CAL_TEMP_MIN_DECI_C) &&
           (dev->calibration_temp_deci_c <= CURRENT_CAL_TEMP_MAX_DECI_C) &&
           finite_in_range(dev->adc_vref_v,
                           CURRENT_ADC_VREF_MIN_V,
                           CURRENT_ADC_VREF_MAX_V) &&
           finite_in_range(dev->sensor_supply_v,
                           CURRENT_SENSOR_SUPPLY_MIN_V,
                           CURRENT_SENSOR_SUPPLY_MAX_V) &&
           (dev->calibration_uncertainty_50a_mA > 0u) &&
           (dev->calibration_uncertainty_800a_mA > 0u) &&
           (dev->calibration_uncertainty_50a_mA <=
            CURRENT_CAL_CONFIDENT_50A_UNCERTAINTY_MA) &&
           (dev->calibration_uncertainty_800a_mA <=
            CURRENT_CAL_CONFIDENT_800A_UNCERTAINTY_MA);
}

#if AMS_CURRENT_PAIRED_START
/* Owner mutex is held by the current task/calibration path. Start independent
 * ADCs back-to-back, then wait against one total timeout. This reduces software
 * skew; it is deliberately NOT advertised as simultaneous hardware sampling. */
static bool current_sensor_read_pair(current_sensor_t *dev)
{
    bool high_started=false, low_started=false, ok=false;
#if AMS_CURRENT_TIMER_TRIGGER
    uint32_t high_trigger=0,low_trigger=0;
    bool trigger_configured=false;
#endif
    uint16_t high=0, low=0;
    dev->count_high_fresh=dev->count_low_fresh=dev->last_read_ok=false;
    if(!dev->hadc_high || !dev->hadc_low || dev->hadc_high==dev->hadc_low ||
       dev->hadc_high->Instance==dev->hadc_low->Instance) goto done;
    if(stm32f767z_adc_switch_channel(dev->hadc_high,dev->channel_high)!=HAL_OK ||
       stm32f767z_adc_switch_channel(dev->hadc_low,dev->channel_low)!=HAL_OK) goto done;
#if AMS_CURRENT_TIMER_TRIGGER
    /* TIM8 is reserved exclusively for an on-demand common ADC trigger.
     * Do not reconfigure a timer already claimed by another subsystem. */
    __HAL_RCC_TIM8_CLK_ENABLE();
    if(TIM8->CR1 || TIM8->CR2 || TIM8->DIER || TIM8->CCER || TIM8->SMCR ||
       TIM8->CCMR1 || TIM8->CCMR2 ||
       ((dev->hadc_high->Instance->CR2|dev->hadc_low->Instance->CR2)&ADC_CR2_ADON)) goto done;
    high_trigger=dev->hadc_high->Instance->CR2 & (ADC_CR2_EXTSEL|ADC_CR2_EXTEN);
    low_trigger=dev->hadc_low->Instance->CR2 & (ADC_CR2_EXTSEL|ADC_CR2_EXTEN);
    dev->hadc_high->Instance->CR2=(dev->hadc_high->Instance->CR2 & ~(ADC_CR2_EXTSEL|ADC_CR2_EXTEN)) |
        ADC_EXTERNALTRIGCONV_T8_TRGO|ADC_EXTERNALTRIGCONVEDGE_RISING;
    dev->hadc_low->Instance->CR2=(dev->hadc_low->Instance->CR2 & ~(ADC_CR2_EXTSEL|ADC_CR2_EXTEN)) |
        ADC_EXTERNALTRIGCONV_T8_TRGO|ADC_EXTERNALTRIGCONVEDGE_RISING;
    TIM8->CR2=TIM_CR2_MMS_1; /* update event -> TRGO, counter remains stopped */
    trigger_configured=true;
#endif
    uint32_t start=HAL_GetTick();
    high_started=true;
    if(HAL_ADC_Start(dev->hadc_high)!=HAL_OK) goto done;
    low_started=true;
    if(HAL_ADC_Start(dev->hadc_low)!=HAL_OK) goto done;
#if AMS_CURRENT_TIMER_TRIGGER
    __DMB();TIM8->EGR=TIM_EGR_UG;__DMB();
#endif
    if(HAL_ADC_PollForConversion(dev->hadc_high,CURRENT_ADC_TIMEOUT_MS)!=HAL_OK) goto done;
    high=(uint16_t)HAL_ADC_GetValue(dev->hadc_high);
    uint32_t elapsed=HAL_GetTick()-start;
    if(elapsed>=CURRENT_ADC_TIMEOUT_MS) goto done;
    if(HAL_ADC_PollForConversion(dev->hadc_low,CURRENT_ADC_TIMEOUT_MS-elapsed)!=HAL_OK) goto done;
    low=(uint16_t)HAL_ADC_GetValue(dev->hadc_low);
    if((uint32_t)(HAL_GetTick()-start)>CURRENT_ADC_TIMEOUT_MS) goto done;
    ok=true;
done:
    if(high_started && HAL_ADC_Stop(dev->hadc_high)!=HAL_OK) ok=false;
    if(low_started && HAL_ADC_Stop(dev->hadc_low)!=HAL_OK) ok=false;
#if AMS_CURRENT_TIMER_TRIGGER
    if(trigger_configured) {
        TIM8->CR2=0;TIM8->SR=0;
        dev->hadc_high->Instance->CR2=(dev->hadc_high->Instance->CR2 & ~(ADC_CR2_EXTSEL|ADC_CR2_EXTEN))|high_trigger;
        dev->hadc_low->Instance->CR2=(dev->hadc_low->Instance->CR2 & ~(ADC_CR2_EXTSEL|ADC_CR2_EXTEN))|low_trigger;
    }
#endif
    if(ok) {
        dev->count_high=high;dev->count_low=low;
        dev->count_high_fresh=dev->count_low_fresh=dev->last_read_ok=true;
    } else current_sensor_set_invalid(dev,CURRENT_SENSOR_REASON_ADC_READ);
    return ok;
}
#endif

#if AMS_TEST_RELAXED && !AMS_CURRENT_PAIRED_START
/* Mean without the highest and lowest sixteenth. Inverter noise lands in the dropped ends; those far
 * from the mean are counted for the noise log. */
static uint16_t current_sensor_middle_mean(current_sensor_t *dev, uint16_t *count, uint8_t n,
                                           uint16_t outlier)
{
    for(uint8_t i = 1u; i < n; i++)
    {
        const uint16_t v = count[i];
        uint8_t k = i;
        for(; (k > 0u) && (count[k - 1u] > v); k--) count[k] = count[k - 1u];
        count[k] = v;
    }
    const uint8_t cut = n / 16u;
    const uint8_t used = (uint8_t)(n - (2u * cut));
    uint32_t sum = 0u;
    for(uint8_t i = cut; i < (uint8_t)(n - cut); i++) sum += count[i];
    const uint16_t mean = (uint16_t)((sum + (used / 2u)) / used);
    for(uint8_t i = 0u; i < n; i++)
    {
        const uint16_t off = (count[i] > mean) ? (uint16_t)(count[i] - mean) :
                                                 (uint16_t)(mean - count[i]);
        if(off > outlier) dev->rejected_sample_count++;
    }
    return mean;
}

#if AMS_CURRENT_STREAM
static bool current_sensor_read_burst(current_sensor_t *dev)
#else
bool current_sensor_read_adc(current_sensor_t *dev)
#endif
{
    if(dev == NULL)
    {
        return false;
    }

    dev->count_high_fresh = false;
    dev->count_low_fresh = false;
    dev->last_read_ok = false;

    uint16_t high[CURRENT_SENSOR_BURST];
    uint16_t low[CURRENT_SENSOR_BURST];
    uint8_t good = 0u;
    uint8_t tried = 0u;
    if((dev->hadc_high != NULL) && (dev->hadc_low != NULL) &&
       (stm32f767z_adc_switch_channel(dev->hadc_high, dev->channel_high) == HAL_OK) &&
       (stm32f767z_adc_switch_channel(dev->hadc_low, dev->channel_low) == HAL_OK))
    {
        for(; tried < CURRENT_SENSOR_BURST; tried++)
        {
            /* Do not wait out every time-out of a dead converter. */
            if((uint8_t)(tried - good) >= CURRENT_SENSOR_BURST_MAX_FAILED) break;
            /* Both converters at once. */
            const bool ok =
                (HAL_ADC_Start(dev->hadc_high) == HAL_OK) &&
                (HAL_ADC_Start(dev->hadc_low) == HAL_OK) &&
                (HAL_ADC_PollForConversion(dev->hadc_high, CURRENT_ADC_TIMEOUT_MS) == HAL_OK) &&
                (HAL_ADC_PollForConversion(dev->hadc_low, CURRENT_ADC_TIMEOUT_MS) == HAL_OK);
            if(ok)
            {
                high[good] = (uint16_t)HAL_ADC_GetValue(dev->hadc_high);
                low[good] = (uint16_t)HAL_ADC_GetValue(dev->hadc_low);
                good++;
            }
            (void)HAL_ADC_Stop(dev->hadc_high);
            (void)HAL_ADC_Stop(dev->hadc_low);
        }
    }
    dev->rejected_sample_count += (uint32_t)(tried - good);
    if(good < (CURRENT_SENSOR_BURST / 2u))
    {
        current_sensor_set_invalid(dev, CURRENT_SENSOR_REASON_ADC_READ);
        return false;
    }

    dev->count_high = current_sensor_middle_mean(dev, high, good,
        CURRENT_SENSOR_50A_CHANNEL_IS_HIGH ? CURRENT_OUTLIER_COUNTS_50A : CURRENT_OUTLIER_COUNTS_800A);
    dev->count_low = current_sensor_middle_mean(dev, low, good,
        CURRENT_SENSOR_50A_CHANNEL_IS_HIGH ? CURRENT_OUTLIER_COUNTS_800A : CURRENT_OUTLIER_COUNTS_50A);
    dev->count_high_fresh = true;
    dev->count_low_fresh = true;
    dev->last_read_ok = true;
    return true;
}
#else
#if AMS_CURRENT_STREAM
static bool current_sensor_read_burst(current_sensor_t *dev)
#else
bool current_sensor_read_adc(current_sensor_t *dev)
#endif
{
    stm32f767z_adc_read_result_t high_result;
    stm32f767z_adc_read_result_t low_result;

    if(dev == NULL)
    {
        return false;
    }

#if AMS_CURRENT_PAIRED_START
    return current_sensor_read_pair(dev);
#endif
    dev->count_high_fresh = false;
    dev->count_low_fresh = false;
    dev->last_read_ok = false;

    if((dev->hadc_high == NULL) || (dev->hadc_low == NULL))
    {
        dev->last_read_ok = false;
        current_sensor_set_invalid(dev, CURRENT_SENSOR_REASON_ADC_READ);
        return false;
    }

    if(stm32f767z_adc_switch_channel(dev->hadc_high, dev->channel_high) != HAL_OK)
    {
        dev->last_read_ok = false;
        current_sensor_set_invalid(dev, CURRENT_SENSOR_REASON_ADC_READ);
        return false;
    }

    high_result = stm32f767z_adc_read_checked(dev->hadc_high, CURRENT_ADC_TIMEOUT_MS);
    if(high_result.status == HAL_OK)
    {
        dev->count_high = high_result.count;
        dev->count_high_fresh = true;
    }
    if(high_result.status != HAL_OK)
    {
        dev->last_read_ok = false;
        current_sensor_set_invalid(dev, CURRENT_SENSOR_REASON_ADC_READ);
        return false;
    }

    if(stm32f767z_adc_switch_channel(dev->hadc_low, dev->channel_low) != HAL_OK)
    {
        dev->last_read_ok = false;
        current_sensor_set_invalid(dev, CURRENT_SENSOR_REASON_ADC_READ);
        return false;
    }

    low_result = stm32f767z_adc_read_checked(dev->hadc_low, CURRENT_ADC_TIMEOUT_MS);
    if(low_result.status == HAL_OK)
    {
        dev->count_low = low_result.count;
        dev->count_low_fresh = true;
    }
    if(low_result.status != HAL_OK)
    {
        dev->last_read_ok = false;
        current_sensor_set_invalid(dev, CURRENT_SENSOR_REASON_ADC_READ);
        return false;
    }

    dev->last_read_ok = true;
    return true;
}
#endif

#if AMS_CURRENT_STREAM
#define CURRENT_STREAM_WAIT_READS 250u  /* 5 s */
static current_stream_t g_stream;

/* One channel in A, as current_sensor_convert() does it, without the deadband. */
static float current_sensor_count_to_a(const current_sensor_t *dev, float count, bool range_50a)
{
    const float sensor_v = (((count * dev->adc_vref_v) / CURRENT_ADC_MAX_COUNT) / SENSOR_DIVIDER_GAIN);
    float a = current_sensor_voltage_to_current(dev, sensor_v,
        range_50a ? DHAB_CH_50A_SENS_V_PER_A_AT_5V : DHAB_CH_800A_SENS_V_PER_A_AT_5V);
    if(current_sensor_offsets_usable(dev))
    {
        a -= range_50a ? dev->zero_offset_50a : dev->zero_offset_800a;
    }
    return -a;  /* discharge is positive, as in current_sensor_convert() */
}

_Static_assert(CURRENT_SENSOR_50A_CHANNEL_IS_HIGH == 0u, "fault_snapshot.h has the 50 A channel in the upper half");
void current_sensor_line(const current_sensor_t *dev, bool range_50a, float *zero, float *a_per_count)
{
    const float at_0 = current_sensor_count_to_a(dev, 0.0f, range_50a);
    const float at_end = current_sensor_count_to_a(dev, CURRENT_ADC_MAX_COUNT, range_50a);
    *a_per_count = (at_0 - at_end) / CURRENT_ADC_MAX_COUNT;
    *zero = (*a_per_count > 0.0f) ? (at_0 / *a_per_count) : 0.0f;
}

/* The last 20 ms. The 50 A channel only if it was in its range all the time. A
 * channel that failed between two readings is still in there: then no average. */
void current_sensor_average(current_sensor_t *dev)
{
    static bool valid_before;
    const bool both_valid = valid_before && dev->current_valid;
    valid_before = dev->current_valid;
    dev->average_valid = false;
    if(!dev->stream_used || !g_stream.full || !both_valid) return;

    const uint32_t column_50a = CURRENT_SENSOR_50A_CHANNEL_IS_HIGH ? 0u : 1u;
    bool range_50a = dev->selected_range == CURRENT_SENSOR_RANGE_50A;
    float sum[2] = {0.0f, 0.0f};        /* 0: 800 A channel, 1: 50 A channel */
    float square[2] = {0.0f, 0.0f};
    for(uint32_t i = 0u; i < CURRENT_STREAM_BLOCKS; i++)
    {
        for(uint32_t k = 0u; k < 2u; k++)
        {
            const float a = current_sensor_count_to_a(dev,
                g_stream.block[i][(k == 1u) ? column_50a : (1u - column_50a)], k == 1u);
            sum[k] += a;
            square[k] += a * a;
            if((k == 1u) && !(fabsf(a) <= CURRENT_50A_USE_LIMIT_A)) range_50a = false;
        }
    }
    const float average[2] = {sum[0] / (float)CURRENT_STREAM_BLOCKS, sum[1] / (float)CURRENT_STREAM_BLOCKS};
    const uint32_t used = range_50a ? 1u : 0u;
    if(range_50a && (fabsf(average[1] - average[0]) >
                     (CURRENT_CHANNEL_AGREE_ABS_A + (CURRENT_CHANNEL_AGREE_PCT * fabsf(average[1])))))
    {
        return;
    }
    dev->average_a = average[used];
    dev->rms_a = sqrtf(square[used] / (float)CURRENT_STREAM_BLOCKS);
    dev->average_valid = isfinite(dev->average_a) && isfinite(dev->rms_a);
}

/* From the ring. If that stopped: polled as before, and the ring starts again. */
bool current_sensor_read_adc(current_sensor_t *dev)
{
    if(dev == NULL) return false;
    dev->stream_used = current_stream_read(&g_stream);
    if(dev->stream_used)
    {
        dev->count_high = (uint16_t)(g_stream.fast[0] + 0.5f);
        dev->count_low = (uint16_t)(g_stream.fast[1] + 0.5f);
        dev->count_high_fresh = true;
        dev->count_low_fresh = true;
        dev->last_read_ok = true;
        return true;
    }
    if(current_stream_running())
    {
        current_stream_stop();
        dev->rejected_sample_count++;
    }
    const bool ok = current_sensor_read_burst(dev);
    static uint32_t waited;
    if(waited < CURRENT_STREAM_WAIT_READS) waited++;
    /* The chip's own supply and temperature need ADC1 too: they come first, once. */
    if((dev->hadc_high != NULL) && (dev->hadc_high->Instance == ADC1) &&
       (dev->hadc_low != NULL) && (dev->hadc_low->Instance == ADC2) &&
       (chip_supply_get().valid || (waited >= CURRENT_STREAM_WAIT_READS)))
    {
        current_stream_start(dev->channel_high, dev->channel_low);
        if(dev->stream_starts != UINT32_MAX) dev->stream_starts++;
    }
    return ok;
}
#endif

float current_sensor_current_read(current_sensor_t *dev)
{
    if(dev == NULL)
    {
        return 0.0f;
    }

    if(current_sensor_read_adc(dev))
    {
        return current_sensor_convert(dev);
    }

    return dev->current;
}
