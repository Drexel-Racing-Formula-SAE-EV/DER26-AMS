/* decoder_smoke_test.c. Author: Mahad Faisal* (2026) */
#include "ams_can_decode.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(expr)                                                        \
    do {                                                                   \
        if(!(expr)) {                                                       \
            fprintf(stderr, "CHECK failed at %s:%d: %s\n",                 \
                    __FILE__, __LINE__, #expr);                            \
            exit(1);                                                       \
        }                                                                  \
    } while(0)

static void be16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8u);
    p[1] = (uint8_t)(v & 0xFFu);
}

static void be24(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)((v >> 16u) & 0xFFu);
    p[1] = (uint8_t)((v >> 8u) & 0xFFu);
    p[2] = (uint8_t)(v & 0xFFu);
}

static void be32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)((v >> 24u) & 0xFFu);
    p[1] = (uint8_t)((v >> 16u) & 0xFFu);
    p[2] = (uint8_t)((v >> 8u) & 0xFFu);
    p[3] = (uint8_t)(v & 0xFFu);
}

static ams_can_frame_t frame(uint32_t id, const uint8_t data[8])
{
    ams_can_frame_t f;
    memset(&f, 0, sizeof(f));
    f.id = id;
    f.dlc = 8u;
    memcpy(f.data, data, 8u);
    return f;
}

static ams_can_frame_t power_frame(uint16_t id, uint8_t data[8])
{
    data[7] = ams_dash_power_crc8(id, data);
    return frame(id, data);
}

static void test_power_limit_frames(void)
{
    ams_dash_state_t s;
    ams_dash_state_init(&s);

    uint8_t dcl[8] = { 0x23u, 0x33u, 0x03u, 0x20u,
                       0x07u, 0xD0u, 0x12u, 0u };
    ams_can_frame_t dclf = power_frame(AMS_POWER_CAN_ID_DCL, dcl);
    CHECK(ams_dash_decode_frame(&s, &dclf, 100u));
    CHECK(s.dcl_current_dA == 800u);
    CHECK(s.dcl_power_10W == 2000u);
    CHECK(s.dcl_binding == 1u);
    CHECK(s.dcl_limiting_segment == 2u);
    CHECK(s.dcl_flags == 0x33u);

    uint8_t ccl[8] = { 0x23u, 0x13u, 0x00u, 0x64u,
                       0x01u, 0x2Cu, 0x23u, 0u };
    ams_can_frame_t cclf = power_frame(AMS_POWER_CAN_ID_CCL, ccl);
    CHECK(ams_dash_decode_frame(&s, &cclf, 100u));
    CHECK(s.ccl_current_dA == 100u);
    CHECK(s.ccl_power_10W == 300u);
    CHECK(s.ccl_binding == 2u);
    CHECK(s.ccl_limiting_segment == 3u);

    uint8_t soh[8] = { 0x23u, 94u, 90u, 125u, 80u,
                       (uint8_t)(0x80u | 70u),
                       (uint8_t)(0x80u | 85u), 0u };
    ams_can_frame_t sohf = power_frame(AMS_POWER_CAN_ID_SOH, soh);
    CHECK(ams_dash_decode_frame(&s, &sohf, 100u));
    CHECK(s.capacity_soh_pct == 94u);
    CHECK(s.capacity_soh_lower_pct == 90u);
    CHECK(s.resistance_growth_upper_pct == 125u);
    CHECK(s.combined_soh_pct == 80u);
    CHECK(s.capacity_confidence_pct == 70u);
    CHECK(s.resistance_confidence_pct == 85u);
    CHECK(s.capacity_soh_valid == 1u);
    CHECK(s.resistance_soh_valid == 1u);

    uint8_t envelope[8] = { 0x23u, 118u, 70u, 65u,
                            11u, 10u, 9u, 0u };
    ams_can_frame_t envf = power_frame(AMS_POWER_CAN_ID_ENVELOPE, envelope);
    CHECK(ams_dash_decode_frame(&s, &envf, 100u));
    CHECK(s.envelope_discharge_a[0] == 118u);
    CHECK(s.envelope_discharge_a[1] == 70u);
    CHECK(s.envelope_discharge_a[2] == 65u);
    CHECK(s.envelope_charge_a[0] == 11u);
    CHECK(s.envelope_charge_a[2] == 9u);

    uint8_t strategy[8] = { 0x23u, 0xEEu, 76u, 62u,
                            0x01u, 0x08u, 65u, 0u };
    ams_can_frame_t strategyf = power_frame(AMS_POWER_CAN_ID_STRATEGY,
                                             strategy);
    CHECK(ams_dash_decode_frame(&s, &strategyf, 100u));
    CHECK(s.mission_profile == 2u);
    CHECK(s.mission_horizon_index == 3u);
    CHECK(s.fuse_authority_valid == 1u);
    CHECK(s.limp_latched == 1u);
    CHECK(s.mission_fallback == 1u);
    CHECK(s.fuse_utilization_pct == 76u);
    CHECK(s.minimum_core_temp_c == 22);
    CHECK(s.thermal_energy_to_target_dWh == 264u);
    CHECK(s.r0_bootstrap_progress_pct == 65u);

    uint8_t bindings[8] = { 0x23u, 0x15u, 0xE2u, 0x64u,
                            0x02u, 0x41u, 0x3Fu, 0u };
    ams_can_frame_t bindingsf = power_frame(AMS_POWER_CAN_ID_BINDINGS,
                                             bindings);
    CHECK(ams_dash_decode_frame(&s, &bindingsf, 100u));
    CHECK(s.envelope_discharge_binding[0] == 1u);
    CHECK(s.envelope_discharge_binding[1] == 5u);
    CHECK(s.envelope_discharge_binding[2] == 14u);
    CHECK(s.envelope_charge_binding[0] == 2u);
    CHECK(s.envelope_charge_binding[2] == 4u);
    CHECK(s.envelope_discharge_segment[2] == 4u);
    CHECK(s.envelope_charge_segment[2] == 0x0Fu);

    CHECK(!ams_dash_power_data_stale(&s, 350u, 250u));
    CHECK(ams_dash_power_data_stale(&s, 351u, 250u));

    dcl[0] = 0x24u;
    dclf = power_frame(AMS_POWER_CAN_ID_DCL, dcl);
    CHECK(ams_dash_decode_frame(&s, &dclf, 120u));
    dcl[0] = 0x25u;
    dclf = power_frame(AMS_POWER_CAN_ID_DCL, dcl);
    dclf.data[3] ^= 0x01u;
    CHECK(!ams_dash_decode_frame(&s, &dclf, 130u));
    CHECK(s.power_crc_error_count == 1u);
    CHECK(s.malformed_frames == 1u);
    dcl[0] = 0x26u;
    dclf = power_frame(AMS_POWER_CAN_ID_DCL, dcl);
    CHECK(ams_dash_decode_frame(&s, &dclf, 140u));
    CHECK(s.power_counter_error_count == 1u);

    dcl[0] = 0x13u;
    dclf = power_frame(AMS_POWER_CAN_ID_DCL, dcl);
    CHECK(!ams_dash_decode_frame(&s, &dclf, 150u));
    CHECK(s.power_version_error_count == 1u);
}

static void test_summary_frames(void)
{
    ams_dash_state_t s;
    ams_dash_state_init(&s);

    const uint8_t heartbeat[8] = {
        AMS_LOGGER_PROTOCOL_VERSION, 42u, 3u, 0x19u, 0x07u, 0x00u, 0x04u, 0xD2u
    };
    ams_can_frame_t hb = frame(AMS_LOGGER_CAN_ID_HEARTBEAT, heartbeat);
    CHECK(ams_dash_decode_frame(&s, &hb, 100u));
    CHECK(s.protocol_version == AMS_LOGGER_PROTOCOL_VERSION);
    CHECK(s.sequence == 42u);
    CHECK(s.status_flags == 0x19u);
    CHECK(s.validity_flags == 0x07u);
    CHECK(s.ams_uptime_s == 1234u);
    CHECK(!ams_dash_data_stale(&s, 1500u, 1500u));
    CHECK(ams_dash_data_stale(&s, 1601u, 1500u));

    uint8_t pack[8] = { 0u };
    be16(&pack[0], 3124u);
    be16(&pack[2], (uint16_t)-123);
    be16(&pack[4], 3201u);
    be16(&pack[6], 4099u);
    ams_can_frame_t pf = frame(AMS_LOGGER_CAN_ID_PACK_ELECTRICAL, pack);
    CHECK(ams_dash_decode_frame(&s, &pf, 120u));
    CHECK(s.pack_voltage_dV == 3124u);
    CHECK(s.current_dA == -123);
    CHECK(s.min_cell_mv == 3201u);
    CHECK(s.max_cell_mv == 4099u);

    uint8_t temp[8] = { 0u };
    be16(&temp[0], 444u);
    be16(&temp[2], 250u);
    be16(&temp[4], 300u);
    temp[6] = 75u;
    temp[7] = 0xA5u;
    ams_can_frame_t tf = frame(AMS_LOGGER_CAN_ID_TEMP_FAN, temp);
    CHECK(ams_dash_decode_frame(&s, &tf, 140u));
    CHECK(s.max_temp_dC == 444);
    CHECK(s.min_temp_dC == 250);
    CHECK(s.avg_temp_dC == 300);
    CHECK(s.max_fan_percent == 75u);
    CHECK(s.temp_flags == 0xA5u);
}

static void test_detail_and_masks(void)
{
    ams_dash_state_t s;
    ams_dash_state_init(&s);

    for(uint8_t seg = 0u; seg < AMS_DASH_SEGMENTS; seg++)
    {
        for(uint8_t sensor = 0u; sensor < AMS_DASH_TEMPS_PER_SEG; sensor++)
        {
            CHECK(s.temp_dC[seg][sensor] == AMS_DASH_TEMP_INVALID);
        }
    }

    uint8_t cells[8] = { 4u, 12u, 0u, 0u, 0u, 0u, 0u, 0u };
    be16(&cells[2], 4012u);
    be16(&cells[4], 4013u);
    be16(&cells[6], 4014u);
    ams_can_frame_t cf = frame(AMS_LOGGER_CAN_ID_CELL_DETAIL, cells);
    CHECK(ams_dash_decode_frame(&s, &cf, 10u));
    CHECK(s.cell_mv[4][12] == 4012u);
    CHECK(s.cell_mv[4][13] == 4013u);
    CHECK(s.cell_mv[4][14] == 4014u);

    uint8_t temps[8] = { 2u, 3u, 0u, 0u, 0u, 0u, 0u, 0u };
    be16(&temps[2], 251u);
    be16(&temps[4], (uint16_t)AMS_DASH_TEMP_INVALID);
    be16(&temps[6], 253u);
    ams_can_frame_t tdf = frame(AMS_LOGGER_CAN_ID_TEMP_DETAIL, temps);
    CHECK(ams_dash_decode_frame(&s, &tdf, 20u));
    CHECK(s.temp_dC[2][3] == 251);
    CHECK(s.temp_dC[2][4] == AMS_DASH_TEMP_INVALID);
    CHECK(s.temp_dC[2][5] == 253);

    const uint8_t mask_a[8] = { 2u, 0x00u, 0xFFu, 0x00u, 0x00u, 0x0Fu, 0x0Fu, 0u };
    ams_can_frame_t maf = frame(AMS_LOGGER_CAN_ID_TEMP_MASKS_A, mask_a);
    CHECK(ams_dash_decode_frame(&s, &maf, 30u));
    CHECK(s.temp_updated_mask[2] == 0x0000FF00u);
    CHECK(s.temp_usable_mask[2] == 0x00000F0Fu);

    const uint8_t mask_b[8] = { 2u, 0x00u, 0x00u, 0x20u, 0x00u, 0x00u, 0x10u, 0u };
    ams_can_frame_t mbf = frame(AMS_LOGGER_CAN_ID_TEMP_MASKS_B, mask_b);
    CHECK(ams_dash_decode_frame(&s, &mbf, 40u));
    CHECK(s.temp_stale_mask[2] == 0x00000020u);
    CHECK(s.temp_invalid_mask[2] == 0x00000010u);

    const uint8_t pec[8] = { 3u, 0x01u, 0x01u, 7u, 0u, 0u, 0u, 0u };
    ams_can_frame_t vf = frame(AMS_LOGGER_CAN_ID_VOLTAGE_PEC, pec);
    CHECK(ams_dash_decode_frame(&s, &vf, 50u));
    CHECK(s.voltage_pec_mask[3] == 0x0101u);
}

static void test_task_health_frame(void)
{
    ams_dash_state_t s;
    ams_dash_state_init(&s);

    const uint8_t task_health[8] = {
        0x12u, 0x34u, 0x00u, 0x1Fu, 0x00u, 0x05u, 0x03u, 0x77u
    };
    ams_can_frame_t th = frame(AMS_LOGGER_CAN_ID_TASK_HEALTH, task_health);
    CHECK(ams_dash_decode_frame(&s, &th, 60u));
    CHECK(s.heartbeat_stale_mask == 0x1234u);
    CHECK(s.heartbeat_seen_mask == 0x001Fu);
    CHECK(s.heartbeat_safety_stale_mask == 0x0005u);
    CHECK(s.task_health_flags == 0x03u);
    CHECK(s.logger_heartbeat_count == 0x77u);
    CHECK(s.logger_frames == 1u);
    CHECK(s.unknown_frames == 0u);
}


static void test_can_diag_frame(void)
{
    ams_dash_state_t s;
    ams_dash_state_init(&s);

    const uint8_t can_diag[8] = {
        0x00u, 0x00u, 0x00u, 0x04u, 0x02u, 0x09u, 0x01u, 0x03u
    };
    ams_can_frame_t cf = frame(AMS_LOGGER_CAN_ID_CAN_DIAG, can_diag);
    CHECK(ams_dash_decode_frame(&s, &cf, 70u));
    CHECK(s.can_error_code == 0x00000004u);
    CHECK(s.can_busoff_count == 2u);
    CHECK(s.can_error_count == 9u);
    CHECK(s.can_recover_count == 1u);
    CHECK(s.can_diag_flags == 0x03u);
    CHECK(s.logger_frames == 1u);
    CHECK(s.unknown_frames == 0u);
}

static void test_extended_diagnostic_frames(void)
{
    ams_dash_state_t s;
    ams_dash_state_init(&s);

    uint8_t safety[8] = { 0u };
    be32(&safety[0], 0xA5A55A5Au);
    safety[4] = 6u;
    safety[5] = 2u;
    safety[6] = 9u;
    safety[7] = 0x5Bu;
    ams_can_frame_t sf = frame(AMS_LOGGER_CAN_ID_SAFETY_DIAG, safety);
    CHECK(ams_dash_decode_frame(&s, &sf, 80u));
    CHECK(s.safety_reset_flags == 0xA5A55A5Au);
    CHECK(s.safety_last_panic_reason == 6u);
    CHECK(s.safety_panic_count == 2u);
    CHECK(s.safety_bms_block_count == 9u);
    CHECK(s.safety_flags == 0x5Bu);

    uint8_t wdg[8] = { 0x07u, 0x08u, 0x00u, 0x2Au, 0x00u, 0x03u, 0x01u, 0xF4u };
    ams_can_frame_t wf = frame(AMS_LOGGER_CAN_ID_WATCHDOG_DIAG, wdg);
    CHECK(ams_dash_decode_frame(&s, &wf, 90u));
    CHECK(s.watchdog_flags == 0x07u);
    CHECK(s.watchdog_last_block_reason == 8u);
    CHECK(s.watchdog_feed_count == 42u);
    CHECK(s.watchdog_block_count == 3u);
    CHECK(s.watchdog_last_feed_age_ds == 500u);

    uint8_t rtos[8] = { 0x04u, 0x00u, 0x02u, 0x00u, 0x01u, 0x02u, 0x55u, 0x07u };
    ams_can_frame_t rf = frame(AMS_LOGGER_CAN_ID_RTOS_DIAG, rtos);
    CHECK(ams_dash_decode_frame(&s, &rf, 95u));
    CHECK(s.rtos_heap_free_div16 == 0x0400u);
    CHECK(s.rtos_heap_min_div16 == 0x0200u);
    CHECK(s.rtos_stack_warn_mask == 0x0102u);
    CHECK(s.rtos_min_stack_high_water_words == 0x55u);
    CHECK(s.rtos_flags == 0x07u);

    uint8_t adbms[8] = { 0x01u, 0x23u, 0x04u, 0x05u, 0x06u, 0x03u, 0x3Fu, 0x07u };
    ams_can_frame_t af = frame(AMS_LOGGER_CAN_ID_ADBMS_DIAG, adbms);
    CHECK(ams_dash_decode_frame(&s, &af, 100u));
    CHECK(s.adbms_scan_count == 0x0123u);
    CHECK(s.adbms_status_diag_count == 4u);
    CHECK(s.adbms_config_diag_count == 5u);
    CHECK(s.adbms_open_wire_diag_count == 6u);
    CHECK(s.adbms_last_diag_status == 3u);
    CHECK(s.adbms_diag_flags == 0x3Fu);
    CHECK(s.adbms_hil_flags == 0x07u);

    uint8_t adc[8] = { 0x0Au, 0xBCu, 0x01u, 0x23u, 0x02u, 0x06u, 0x3Fu, 0x02u };
    ams_can_frame_t adcf = frame(AMS_LOGGER_CAN_ID_CURRENT_ADC, adc);
    CHECK(ams_dash_decode_frame(&s, &adcf, 105u));
    CHECK(s.current_adc_high_count == 0x0ABCu);
    CHECK(s.current_adc_low_count == 0x0123u);
    CHECK(s.current_selected_range == 2u);
    CHECK(s.current_meas_reason == 6u);
    CHECK(s.current_adc_flags == 0x3Fu);
    CHECK(s.current_zero_cal_count == 2u);

    uint8_t charger[8] = { 0xFFu, 0x9Cu, 0x04u, 0x00u, 0x03u, 0x09u, 0x0Au, 0x02u };
    ams_can_frame_t chf = frame(AMS_LOGGER_CAN_ID_CHARGER_DETAIL, charger);
    CHECK(ams_dash_decode_frame(&s, &chf, 106u));
    CHECK(s.charger_read_current_dA == -100);
    CHECK(s.charger_disable_reason_mask == 0x0400u);
    CHECK(s.charger_last_tx_status == 3u);
    CHECK(s.charger_tx_count == 9u);
    CHECK(s.charger_rx_count == 10u);
    CHECK(s.charger_tx_fail_count == 2u);
}


static void test_sensor_diagnostic_frames(void)
{
    ams_dash_state_t s;
    ams_dash_state_init(&s);

    uint8_t td[8] = { 0u };
    be16(&td[0], 456u);
    be16(&td[2], 78u);
    td[4] = 0x1Fu;
    td[5] = 3u;
    td[6] = 42u;
    td[7] = 0x13u;
    ams_can_frame_t tdf = frame(AMS_LOGGER_CAN_ID_TEMP_DIAG, td);
    CHECK(ams_dash_decode_frame(&s, &tdf, 55u));
    CHECK(s.temp_filtered_max_dC == 456);
    CHECK(s.temp_max_rate_dC_per_s == 78);
    CHECK(s.temp_diag_flags == 0x1Fu);
    CHECK(s.fan_control_reason == 3u);
    CHECK(s.fan_command_percent == 42u);
    CHECK(s.fan_diag_flags == 0x13u);

    uint8_t ta[8] = { 2u };
    be24(&ta[1], 0x000123u);
    be24(&ta[4], 0x000456u);
    ta[7] = 0x21u;
    ams_can_frame_t taf = frame(AMS_LOGGER_CAN_ID_TEMP_DIAG_A, ta);
    CHECK(ams_dash_decode_frame(&s, &taf, 56u));
    CHECK(s.temp_open_mask[2] == 0x000123u);
    CHECK(s.temp_short_mask[2] == 0x000456u);

    uint8_t tb[8] = { 2u };
    be24(&tb[1], 0x000789u);
    be24(&tb[4], 0x000ABCu);
    tb[7] = 0x43u;
    ams_can_frame_t tbf = frame(AMS_LOGGER_CAN_ID_TEMP_DIAG_B, tb);
    CHECK(ams_dash_decode_frame(&s, &tbf, 57u));
    CHECK(s.temp_jump_mask[2] == 0x000789u);
    CHECK(s.temp_rate_rise_mask[2] == 0x000ABCu);

    uint8_t vd[8] = { 4u, 0x12u, 0x34u, 0xABu, 0xCDu, 2u, 4u, 3u };
    ams_can_frame_t vdf = frame(AMS_LOGGER_CAN_ID_VOLTAGE_DIAG, vd);
    CHECK(ams_dash_decode_frame(&s, &vdf, 58u));
    CHECK(s.voltage_jump_mask[4] == 0x1234u);
    CHECK(s.voltage_stuck_mask[4] == 0xABCDu);
}

static void test_estimator_and_hil_frames(void)
{
    ams_dash_state_t s;
    ams_dash_state_init(&s);

    uint8_t est[8] = { 2u, 0xA5u, 0x26u, 0xF2u, 0xFFu, 0x9Cu, 0x04u, 0xD2u };
    ams_can_frame_t ef = frame(AMS_DASH_CAN_ID_ESTIMATOR_STATUS, est);
    CHECK(ams_dash_decode_frame(&s, &ef, 110u));
    CHECK(s.estimator_active_index == 2u);
    CHECK(s.estimator_flags == 0xA5u);
    CHECK(s.estimator_soc_centi_pct == 9970u);
    CHECK(s.estimator_innovation_mV == -100);
    CHECK(s.estimator_r0_0p01_mohm == 1234u);
    CHECK(s.estimator_last_rx_ms == 110u);

    uint8_t meas[8] = { 0x79u, 0x18u, 0xFBu, 0x2Eu, 0x09u, 0xC4u, 0x11u, 0x00u };
    ams_can_frame_t mf = frame(AMS_DASH_CAN_ID_HIL_MEAS, meas);
    CHECK(ams_dash_decode_frame(&s, &mf, 120u));
    CHECK(s.hil_pack_voltage_cV == 31000u);
    CHECK(s.hil_current_cA == -1234);
    CHECK(s.hil_surface_temp_cC == 2500);
    CHECK((s.hil_flags & 0x01u) != 0u);

    uint8_t truth[8] = { 0x22u, 0xB8u, 0x0Au, 0x28u, 0x12u, 0x00u, 0x10u, 0x20u };
    ams_can_frame_t tf = frame(AMS_DASH_CAN_ID_HIL_TRUTH, truth);
    CHECK(ams_dash_decode_frame(&s, &tf, 130u));
    CHECK(s.hil_soc_centi_pct == 8888u);
    CHECK(s.hil_core_temp_cC == 2600);
    CHECK(s.hil_plant_step == 0x001020u);
    CHECK((s.hil_flags & 0x02u) != 0u);

    uint8_t summary[8] = { 0x0Cu, 0x81u, 0x0Fu, 0xA0u, 0x11u, 0x94u, 0x0Bu, 0xB8u };
    ams_can_frame_t hf = frame(AMS_DASH_CAN_ID_HIL_SUMMARY, summary);
    CHECK(ams_dash_decode_frame(&s, &hf, 140u));
    CHECK(s.hil_min_cell_mv == 3201u);
    CHECK(s.hil_max_cell_mv == 4000u);
    CHECK(s.hil_max_temp_cC == 4500);
    CHECK(s.hil_avg_temp_cC == 3000);
    CHECK((s.hil_flags & 0x04u) != 0u);
}

static void test_rejects_non_contract_frames(void)
{
    ams_dash_state_t s;
    ams_dash_state_init(&s);

    const uint8_t data[8] = { 0u };
    ams_can_frame_t ext = frame(AMS_LOGGER_CAN_ID_HEARTBEAT, data);
    ext.extended = true;
    CHECK(!ams_dash_decode_frame(&s, &ext, 10u));
    CHECK(s.ignored_frames == 1u);
    CHECK(s.unknown_frames == 0u);

    ams_can_frame_t short_frame = frame(AMS_LOGGER_CAN_ID_HEARTBEAT, data);
    short_frame.dlc = 7u;
    CHECK(!ams_dash_decode_frame(&s, &short_frame, 20u));
    CHECK(s.malformed_frames == 1u);

    ams_can_frame_t ignored = frame(AMS_DASH_CAN_ID_ECU_AMS, data);
    CHECK(!ams_dash_decode_frame(&s, &ignored, 25u));
    CHECK(s.ignored_frames == 2u);

    ams_can_frame_t unknown = frame(0x123u, data);
    CHECK(!ams_dash_decode_frame(&s, &unknown, 30u));
    CHECK(s.rx_frames == 4u);
    CHECK(s.unknown_frames == 1u);
    CHECK(s.logger_frames == 0u);
}

int main(void)
{
    test_power_limit_frames();
    test_summary_frames();
    test_detail_and_masks();
    test_task_health_frame();
    test_can_diag_frame();
    test_extended_diagnostic_frames();
    test_sensor_diagnostic_frames();
    test_estimator_and_hil_frames();
    test_rejects_non_contract_frames();
    puts("decoder_smoke_test PASS");
    return 0;
}
