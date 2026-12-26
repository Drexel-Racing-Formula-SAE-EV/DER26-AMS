/*
 * cell_debug.h
 * Author: Mahad Faisal* (2026)
 *
 * What the command line needs of the cell monitor library to look at the chips and the bus.
 * Only app/cli may include it (host_tests/cell_monitor/run.sh checks that). Everything else
 * uses cell_monitor.h.
 */
#ifndef CELL_DEBUG_H
#define CELL_DEBUG_H

#include <stddef.h>
#include "drivers/cell_monitor/adbms6830_data.h"

typedef enum
{
    ADBMS6830_SCOPE_WAKE = 0,
    ADBMS6830_SCOPE_CMD,
    ADBMS6830_SCOPE_READ,
    ADBMS6830_SCOPE_PATTERN
} adbms6830_scope_mode_t;

const char *adbms6830_cfgb_write_reason_str(adbms6830_cfgb_write_reason_t reason);
void adbms6830_wakeup(adbms6830_driver_t* dev);
void adbms6830_wakeup_cold(adbms6830_driver_t* dev);
cell_result_t adbms6830_us_delay(adbms6830_driver_t* dev, uint16_t microseconds);
const adbms6830_session_health_t *adbms6830_session_health_get(const adbms6830_driver_t *dev);
cell_result_t adbms6830_session_inject_gap_once(adbms6830_driver_t *dev,
                                                       uint32_t gap_us,
                                                       bool bypass_guard);
void adbms6830_spi_debug_enable(adbms6830_driver_t *dev, bool enable);
void adbms6830_spi_debug_clear(adbms6830_driver_t *dev);
const adbms6830_spi_debug_t *adbms6830_spi_debug_get(const adbms6830_driver_t *dev);
const char *adbms6830_spi_op_str(adbms6830_spi_op_t op);
cell_result_t adbms6830_spi_probe_rdcfga(adbms6830_driver_t *dev);
cell_result_t adbms6830_spi_probe_rdcfga_on_string(adbms6830_driver_t *dev, adbms_string string);
cell_result_t adbms6830_scope_activity(adbms6830_driver_t *dev,
                                           adbms_string string,
                                           adbms6830_scope_mode_t mode,
                                           uint16_t repeat_count);
cell_result_t adbms6830_read_sid(adbms6830_driver_t *dev);
cell_result_t adbms6830_read_status(adbms6830_driver_t *dev, bool inject_spiflt);
cell_result_t adbms6830_refresh_diagnostics(adbms6830_driver_t *dev);
/* Transport/integrity validity is intentionally separate from the diagnostic
 * fault policy.  A clean Status A-E/SID image can be transported correctly
 * while CSxFLT legitimately reports the known S-routing defect. */
bool adbms6830_diagnostic_transport_ok(const adbms6830_driver_t *dev);
/* True when all status/reference classes other than C-vs-S redundancy are
 * healthy.  CSxFLT is reported separately and remains safety-gating in the
 * normal REDUNDANT_CS build. */
bool adbms6830_non_cs_diagnostics_ok(const adbms6830_driver_t *dev);
cell_result_t adbms6830_clear_all_flags(adbms6830_driver_t *dev);
const adbms6830_diag_health_t *adbms6830_diag_health_get(const adbms6830_driver_t *dev);
void adbms6830_diag_health_clear(adbms6830_driver_t *dev);
cell_result_t adbms6830_verify_config_readback(adbms6830_driver_t *dev);
cell_result_t adbms6830_run_cell_adc_self_test(adbms6830_driver_t *dev);
/* Bench diagnostic: recreate the startup redundant conversion, snapshot both
 * primary C-ADC and redundant S-ADC registers, then read the fresh CSxFLT
 * image.  A CELL_OK result means the capture is complete and transport-clean;
 * CSxFLT may still be nonzero and is reported through dev->diag[]. */
cell_result_t adbms6830_capture_cs_comparison(adbms6830_driver_t *dev);
/* Bench diagnostic: issue one standalone ADSV conversion with open-wire and
 * discharge switches disabled, then retain raw RDSVA-RDSVF packets and decode
 * only transport-valid S-cell codes.  It does not change application safety
 * readiness, BMS_OK, balancing state, or primary C-ADC publication. */
cell_result_t adbms6830_capture_s_adc(adbms6830_driver_t *dev);
/* Standalone C-ADC capture with PLCADC completion polling. */
cell_result_t adbms6830_capture_c_adc(adbms6830_driver_t *dev);
/* Profile one C, S or AUX conversion using the corresponding polling command. */
cell_result_t adbms6830_profile_conversion_timing(
    adbms6830_driver_t *dev,
    adbms6830_timing_kind_t kind,
    adbms6830_timing_result_t *result);
/* One safe configuration write/readback cycle. The caller must ensure all
 * discharge/PWM shadows are zero before using this service diagnostic. */
cell_result_t adbms6830_config_write_readback_cycle(
    adbms6830_driver_t *dev,
    adbms6830_config_cycle_result_t *result);
/* Re-establish identity, configuration, references and one C-ADC image after
 * an externally imposed idle/disconnect interval. Application safety latches
 * and readiness are not modified by this diagnostic sequence. */
cell_result_t adbms6830_recovery_check(adbms6830_driver_t *dev);
/* Read one named register group without decoding it. */
cell_result_t adbms6830_read_raw_register(adbms6830_driver_t *dev,
                                              adbms6830_raw_register_t reg,
                                              adbms6830_raw_read_t *result);
const char *adbms6830_raw_register_name(adbms6830_raw_register_t reg);
const char *adbms6830_timing_kind_name(adbms6830_timing_kind_t kind);
cell_result_t adbms6830_run_aux_gpio_diagnostic(adbms6830_driver_t *dev);
void adbms6830_resync_command_counter_tracking(adbms6830_driver_t *dev);

/* Pure helpers shared by the live ADG728 path and software-only validation.
 * Keeping them inline makes the host test and target use the exact same route
 * and ACK interpretation without introducing a second implementation. */
static inline bool adbms6830_temp_sensor_route(
    uint8_t sensor_num,
    adbms6830_temp_route_t *route_out)
{
    if((sensor_num >= ADBMS6830_TEMP_SENSOR_COUNT) || (route_out == NULL))
    {
        return false;
    }

    route_out->sensor_num = sensor_num;
    route_out->mux_idx = (uint8_t)(sensor_num / 8u);
    route_out->mux_address = (uint8_t)(0x4Cu + route_out->mux_idx);
    route_out->switch_index = (uint8_t)(sensor_num % 8u);
    route_out->switch_mask = (uint8_t)(1u << route_out->switch_index);
    route_out->gpio_channel = route_out->mux_idx;
    return true;
}

static inline bool adbms6830_comm_address_acknowledged(
    const uint8_t packet[RX_DATA])
{
    /* ADBMS6830B Table 35 post-STCOMM readback:
     * ICOMM0=0x6 means the master generated START and FCOMM0=0x7 means
     * the slave generated ACK on the address byte. */
    return (packet != NULL) &&
           ((packet[0] >> 4u) == 0x06u) &&
           ((packet[0] & 0x0Fu) == 0x07u);
}

static inline bool adbms6830_comm_data_acknowledged(
    const uint8_t packet[RX_DATA])
{
    uint8_t icomm1;

    if(packet == NULL)
    {
        return false;
    }

    /* After STCOMM, ICOMM1 is a readback of the actual inter-byte SDA
     * state, not necessarily the 0x0 blank code that was written:
     *   0x0 = blank, SDA held low between bytes
     *   0x7 = blank, SDA held high between bytes
     * Both are valid blank readback states. FCOMM1=0x7 is the actual
     * slave-generated ACK for the data byte. Real ADG728 hardware returns
     * 0x77 here when SDA rises between the address and data bytes. */
    icomm1 = (uint8_t)(packet[2] >> 4u);
    return ((icomm1 == 0x00u) || (icomm1 == 0x07u)) &&
           ((packet[2] & 0x0Fu) == 0x07u);
}

static inline bool adbms6830_comm_write_acknowledged(
    const uint8_t packet[RX_DATA])
{
    return adbms6830_comm_address_acknowledged(packet) &&
           adbms6830_comm_data_acknowledged(packet);
}

/* Bench-only diagnostic capture. It records raw RDCOMM and RDAUXA packets,
 * decoded ACK masks, stage statuses, and optionally performs an AUX capture
 * even when the ADG728 write did not acknowledge. Forced samples are never
 * marked publishable unless the normal acknowledged selection path passed. */
cell_result_t adbms6830_temp_debug_capture(adbms6830_driver_t *dev,
                                                uint8_t sensor_num,
                                                bool force_aux_capture);

/* Non-driving bench diagnostic for the ADG728 bus. It samples GPIO4/SDA and
 * GPIO5/SCL through RDAUXB without issuing WRCOMM or STCOMM. */
cell_result_t adbms6830_temp_bus_idle_capture(adbms6830_driver_t *dev);

/* Active service diagnostic for the complete ADG728 address range 0x4C-0x4F.
 * It writes control byte 0x00 (all switches open), records per-address ACK and
 * transport evidence, never publishes temperature data, and invalidates cached
 * mux selections before returning. */
cell_result_t adbms6830_temp_bus_scan_capture(adbms6830_driver_t *dev);

#endif
