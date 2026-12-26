/**
* @file cli_bringup.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief bringup command: the bench bring-up summaries
* @version 0.1
* @date 2023-10-24
*
* @copyright Copyright (c) 2023
*
*/

#include "app/cli/cli_internal.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static const char *cli_passfail(bool ok)
{
    return ok ? "PASS" : "FAIL";
}

static const char *cli_passblock(bool ok)
{
    return ok ? "PASS" : "BLOCKED";
}

static bool cli_spi6_mode3_ok(const SPI_HandleTypeDef *hspi)
{
    return (hspi != NULL) &&
           (hspi->Init.CLKPolarity == SPI_POLARITY_HIGH) &&
           (hspi->Init.CLKPhase == SPI_PHASE_2EDGE) &&
           (hspi->Init.FirstBit == SPI_FIRSTBIT_MSB);
}

static bool cli_preview_all_value(const uint8_t *buf, uint16_t len, uint8_t value)
{
    if((buf == NULL) || (len == 0u))
    {
        return false;
    }

    for(uint16_t i = 0u; i < len; i++)
    {
        if(buf[i] != value)
        {
            return false;
        }
    }

    return true;
}

static uint16_t cli_expected_ic_mask(uint8_t count)
{
    uint16_t mask = 0u;
    uint8_t bounded = (count > NSMBS) ? NSMBS : count;

    for(uint8_t i = 0u; i < bounded; i++)
    {
        mask |= (uint16_t)(1u << i);
    }

    return mask;
}

static uint16_t cli_sid_valid_mask(const adbms6830_driver_t *smb, uint8_t count)
{
    uint16_t mask = 0u;

    if(smb == NULL)
    {
        return 0u;
    }

    for(uint8_t i = 0u; i < count; i++)
    {
        if(smb->diag[i].sid_valid)
        {
            mask |= (uint16_t)(1u << i);
        }
    }

    return mask;
}

static uint16_t cli_stat_valid_mask(const adbms6830_driver_t *smb, uint8_t count)
{
    uint16_t mask = 0u;

    if(smb == NULL)
    {
        return 0u;
    }

    for(uint8_t i = 0u; i < count; i++)
    {
        if(smb->diag[i].statc_valid && smb->diag[i].statd_valid && smb->diag[i].state_valid)
        {
            mask |= (uint16_t)(1u << i);
        }
    }

    return mask;
}

static bool cli_charger_hw_fault(const charger_t *ccs)
{
    return (ccs != NULL) &&
           (ccs->hardware_fail || ccs->overtemp_fail ||
            ccs->input_volt_fail || ccs->voltage_sense_fail ||
            ccs->remote_communication_fail || ccs->communication_fail || ccs->tx_fail);
}

static uint32_t cli_charger_rx_age_ms(const charger_t *ccs)
{
    if((ccs == NULL) || (ccs->last_rx_tick == 0u))
    {
        return 0xFFFFFFFFu;
    }

    return osKernelGetTickCount() - ccs->last_rx_tick;
}

int get_bringup(int argc, char *argv[])
{
    int ret = 0;
    const char *mode = ((argc >= 2) && (argv != NULL) && (argv[1] != NULL)) ? argv[1] : "help";
    adbms6830_driver_t *smb = &data->acc.smb;
    adbms2950_driver_t *apm = &data->acc.apm;
    charger_t *ccs = &data->board.charger;
    const adbms6830_spi_debug_t *smb_dbg = adbms6830_spi_debug_get(smb);
    const adbms6830_diag_health_t *smb_health = adbms6830_diag_health_get(smb);
    const adbms2950_spi_debug_t *apm_dbg = adbms2950_spi_debug_get(apm);
    uint8_t smb_count = smb_ic_count(smb);
    uint16_t expected_mask = cli_expected_ic_mask(smb_count);

    if(!strcmp(mode, "help"))
    {
        ret |= cli_printline(cli, "bringup board          - LV board-only checklist, no accumulator required");
        ret |= cli_printline(cli, "bringup adbms6830      - SMB chain SPI/CS/PEC/SID/status summary");
        if(AMS_ENABLE_APM_2950)
        {
            ret |= cli_printline(cli, "bringup apm2950        - ADBMS2950 advisory summary");
        }
        ret |= cli_printline(cli, "bringup charger-lv     - charger CAN low-voltage sniffer checklist");
        ret |= cli_printline(cli, "bringup charger-battery - stricter charger test once battery path is safe");
        ret |= cli_printline(cli, "bringup ready          - profile authority and BMS_OK supervisor status");
        ret |= cli_printline(cli, "bringup snapshot       - compact state snapshot");
        ret |= cli_printline(cli, "bringup evidence       - bench evidence to capture before changing phase");
        snprintf(outline, CLI_LINESZ, "Configured chain: %u SMBs on string %s; APM enabled:%d",
                 (unsigned)NSMBS, cli_adbms_string_str(ACCUMULATOR_SMB_STRING),
                 AMS_ENABLE_APM_2950);
        ret |= cli_printline(cli, outline);
        return ret;
    }

    if(!strcmp(mode, "board") || !strcmp(mode, "snapshot"))
    {
        SPI_HandleTypeDef *hspi = cell_board_spi(smb);
        current_sensor_t current_snapshot;
        ams_current_window_lock();
        current_snapshot = data->board.current_sensor;
        ams_current_window_unlock();
        const current_sensor_t *cs = &current_snapshot;
        int sensor_high_whole;
        int sensor_high_decimal;
        int sensor_low_whole;
        int sensor_low_decimal;
        bool spi_ok = cli_spi6_mode3_ok(hspi);
        bool current_alive = data->current_valid && cs->last_read_ok &&
                             (fabsf(cs->sensor_voltage_high - 2.5f) <= 0.35f) &&
                             (fabsf(cs->sensor_voltage_low - 2.5f) <= 0.35f) &&
                             (fabsf(data->current) <= 5.0f);

        cli_fixed3(cs->sensor_voltage_high, &sensor_high_whole, &sensor_high_decimal);
        cli_fixed3(cs->sensor_voltage_low, &sensor_low_whole, &sensor_low_decimal);

        snprintf(outline, CLI_LINESZ,
                 "BRINGUP BOARD build:%s state:%s BMS_OK:%d inhibit:%d",
                 AMS_BUILD_PROFILE_NAME,
                 ams_state_to_str(data->state),
                 data->bms_state,
                 data->bms_output_inhibit);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "spi6=%s CPOL:%s CPHA:%s first:%s",
                 cli_passfail(spi_ok),
                 (hspi != NULL) ? cli_spi_polarity_str(hspi->Init.CLKPolarity) : "NULL",
                 (hspi != NULL) ? cli_spi_phase_str(hspi->Init.CLKPhase) : "NULL",
                 ((hspi != NULL) && (hspi->Init.FirstBit == SPI_FIRSTBIT_MSB)) ? "MSB" : "not_MSB");
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "current_zero=%s valid:%d reason:%s adcH:%u adcL:%u sensorH:%d.%03d sensorL:%d.%03d",
                 current_alive ? "PASS" : "WARN",
                 data->current_valid,
                 current_sensor_reason_str(data->current_meas_reason),
                 cs->count_high,
                 cs->count_low,
                 sensor_high_whole,
                 sensor_high_decimal,
                 sensor_low_whole,
                 sensor_low_decimal);
        ret |= cli_printline(cli, outline);

        ret |= cli_printline(cli, "current_zero note: PASS if DHAB is LV-powered; WARN can be OK if harness omits DHAB");

        snprintf(outline, CLI_LINESZ,
                 "no_accumulator voltage:%s temp:%s expected_not_ready_without_cells",
                 data->voltage_valid ? "present" : "not_ready",
                 data->temp_valid ? "present" : "not_ready");
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "heartbeat seen:0x%04X stale:0x%04X safety:0x%04X",
                 data->heartbeat.seen_mask,
                 data->heartbeat.stale_mask,
                 data->heartbeat.safety_stale_mask);
        ret |= cli_printline(cli, outline);

        ret |= cli_printline(cli, "pin_check: run spi pins; use spi cspins both 10 to compare PE4 vs PF4");
        ret |= cli_printline(cli, "scope_check: run spi cs a pulse 10, then spi scope a read 20");

        if(!strcmp(mode, "snapshot"))
        {
            snprintf(outline, CLI_LINESZ,
                     "faults hard:%d voltage:%d temp:%d current:%d charger:%d adbms_diag:%d",
                     data->hard_fault,
                     data->voltage_fault,
                     data->temp_fault,
                     data->current_fault,
                     data->charger_fault,
                     data->adbms_diag_fault);
            ret |= cli_printline(cli, outline);
        }
        return ret;
    }

    if(!strcmp(mode, "adbms6830") || !strcmp(mode, "chain"))
    {
        uint16_t sid_mask = cli_sid_valid_mask(smb, smb_count);
        uint16_t stat_mask = cli_stat_valid_mask(smb, smb_count);
        bool mode_ok = cli_spi6_mode3_ok(cell_board_spi(smb));
        bool hal_ok = (smb_dbg != NULL) && (smb_dbg->last_status == CELL_OK) &&
                      (smb_dbg->last_xfer_status == CELL_OK);
        bool pec_ok = (smb_dbg != NULL) &&
                      ((smb_dbg->last_read_pec_fail_mask & expected_mask) == 0u) &&
                      (((smb_dbg->last_read_pec_pass_mask & expected_mask) == expected_mask) ||
                       (smb_dbg->rx_count == 0u));
        bool rx_all_zero = (smb_dbg != NULL) &&
                           cli_preview_all_value(smb_dbg->last_rx_preview,
                                                 ADBMS6830_SPI_DEBUG_PREVIEW_BYTES,
                                                 0x00u);
        bool rx_all_ff = (smb_dbg != NULL) &&
                         cli_preview_all_value(smb_dbg->last_rx_preview,
                                               ADBMS6830_SPI_DEBUG_PREVIEW_BYTES,
                                               0xFFu);

        snprintf(outline, CLI_LINESZ,
                 "BRINGUP ADBMS6830 ic:%u expected_mask:0x%04X scan:%d debug:%d",
                 smb_count,
                 expected_mask,
                 data->adbms_scan_active,
                 (smb_dbg != NULL) ? smb_dbg->enabled : 0);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "startup=%s init:%s timer=%s timer_status:%s",
                 cli_passfail(data->acc.smb_ready && data->acc.delay_timer_ready),
                 cli_cell_result_str(data->acc.smb_init_status),
                 cli_passfail(data->acc.delay_timer_ready),
                 cli_hal_status_str(data->acc.delay_timer_status));
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "mode=%s last_op:%s string:%s status:%s tx:%lu rx:%lu err:%lu",
                 cli_passfail(mode_ok),
                 (smb_dbg != NULL) ? adbms6830_spi_op_str(smb_dbg->last_op) : "none",
                 ((smb_dbg != NULL) && (smb_dbg->last_string == STRING_A)) ? "CS_A" : "CS_B",
                 (smb_dbg != NULL) ? cli_cell_result_str(smb_dbg->last_status) : "NULL",
                 (unsigned long)((smb_dbg != NULL) ? smb_dbg->tx_count : 0u),
                 (unsigned long)((smb_dbg != NULL) ? smb_dbg->rx_count : 0u),
                 (unsigned long)((smb_dbg != NULL) ? smb_dbg->error_count : 0u));
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "response=%s hal=%s pec=%s pass:0x%04X fail:0x%04X cmd_mis:0x%04X",
                 ((smb_dbg == NULL) || (smb_dbg->rx_count == 0u)) ? "NO_READ" :
                     (rx_all_zero ? "FAIL all_zero" : (rx_all_ff ? "FAIL all_ff" : "PASS changing")),
                 cli_passfail(hal_ok),
                 cli_passfail(pec_ok),
                 (smb_dbg != NULL) ? smb_dbg->last_read_pec_pass_mask : 0u,
                 (smb_dbg != NULL) ? smb_dbg->last_read_pec_fail_mask : 0u,
                 (smb_dbg != NULL) ? smb_dbg->cmd_counter_mismatch_mask : 0u);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "sid=%s mask:0x%04X stat=%s mask:0x%04X diag_fault:%d cfg:%d stat:%d ow:%d balance:%d",
                 cli_passfail((sid_mask & expected_mask) == expected_mask),
                 sid_mask,
                 cli_passfail((stat_mask & expected_mask) == expected_mask),
                 stat_mask,
                 data->adbms_diag_fault,
                 data->adbms_config_fault,
                 data->adbms_status_fault,
                 data->adbms_open_wire_fault,
                 data->adbms_balance_write_fault);
        ret |= cli_printline(cli, outline);

        if(smb_health != NULL)
        {
            snprintf(outline, CLI_LINESZ,
                     "health status:%s cfg:0x%04X sticky_pec:0x%04X sticky_cmd:0x%04X",
                     cli_cell_result_str(smb_health->last_status),
                     smb_health->config_mismatch_mask,
                     smb_health->sticky_pec_fail_mask,
                     smb_health->sticky_cmd_counter_mismatch_mask);
            ret |= cli_printline(cli, outline);
        }

        ret |= cli_printline(cli, "Use spi health for passive polling and spi help for service diagnostics");
        return ret;
    }

    if(!strcmp(mode, "apm2950") || !strcmp(mode, "apm"))
    {
        if(!AMS_ENABLE_APM_2950)
            return cli_result(CLI_RESULT_UNAVAILABLE, "ADBMS2950 support is disabled in this build");
        const adbms2950_calibration_t *apm_calibration =
            adbms2950_calibration_get(apm);
        bool initialized = data->acc.apm_ready && apm->health.initialized;
        bool rx_all_zero = (apm_dbg != NULL) &&
                           cli_preview_all_value(apm_dbg->last_rx_preview,
                                                 ADBMS2950_SPI_DEBUG_PREVIEW_BYTES,
                                                 0x00u);
        bool rx_all_ff = (apm_dbg != NULL) &&
                         cli_preview_all_value(apm_dbg->last_rx_preview,
                                               ADBMS2950_SPI_DEBUG_PREVIEW_BYTES,
                                               0xFFu);

        snprintf(outline, CLI_LINESZ,
                 "%s APM2950 initialized:%d build_enabled:%d ADVISORY_NON_GATING",
#if AMS_APM_STANDALONE_EVAL_BENCH
                 "STANDALONE_EVAL",
#else
                 "FINAL_RING",
#endif
                 initialized,
                 AMS_ENABLE_APM_2950);
        ret |= cli_printline(cli, outline);

		snprintf(outline, CLI_LINESZ,
		         "init:%s sid:%d cfg:%d dividers:%s",
		         cli_hal_status_str(data->acc.apm_init_status),
		         apm->health.sid_valid,
		         apm->health.config_valid,
		         apm->health.hv_dividers_enabled ? "ON" : "OFF");
		ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "mode=%s op:%s status:%s tx:%lu rx:%lu err:%lu ics:%u",
                 cli_passfail(cli_spi6_mode3_ok(apm->hspi)),
                 (apm_dbg != NULL) ? adbms2950_spi_op_str(apm_dbg->last_op) : "none",
                 (apm_dbg != NULL) ? cli_hal_status_str(apm_dbg->last_status) : "NULL",
                 (unsigned long)((apm_dbg != NULL) ? apm_dbg->tx_count : 0u),
                 (unsigned long)((apm_dbg != NULL) ? apm_dbg->rx_count : 0u),
                 (unsigned long)((apm_dbg != NULL) ? apm_dbg->error_count : 0u),
                 (unsigned)apm->num_ics);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "response=%s pec_pass:0x%04X pec_fail:0x%04X profile:%s scaling=BENCH_UNVALIDATED",
                 ((apm_dbg == NULL) || (apm_dbg->rx_count == 0u)) ? "NO_READ" :
                     (rx_all_zero ? "FAIL all_zero" : (rx_all_ff ? "FAIL all_ff" : "PASS changing")),
                 (apm_dbg != NULL) ? apm_dbg->last_read_pec_pass_mask : 0u,
                 (apm_dbg != NULL) ? apm_dbg->last_read_pec_fail_mask : 0u,
                 (apm_calibration != NULL) ?
                     adbms2950_calibration_profile_str(apm_calibration->profile) :
                     "INVALID");
        ret |= cli_printline(cli, outline);
		ret |= cli_printline(cli, "next EVAL: apm profile eval -> apm status -> apm sid -> apm config -> apm eeprom -> apm sample -> apm redundant; keep HV dividers disabled");
        return ret;
    }

    if(!strcmp(mode, "charger-lv") || !strcmp(mode, "charger"))
    {
        uint16_t v_deci = CHARGE_MAX_VOLTAGE_DECIV;
        uint16_t i_deci = CHARGE_MAX_CURRENT_DECIA;
        uint32_t age_ms = cli_charger_rx_age_ms(ccs);

        ret |= cli_printline(cli, "BRINGUP CHARGER_LV battery_required=NO sniffer_required=YES");
        snprintf(outline, CLI_LINESZ,
                 "protocol tx:0x%08lX rx:0x%08lX BYTE5/data[4] 0=allow 1=disable",
                 (unsigned long)CCS_CANBUS_ID,
                 (unsigned long)CHARGER_RX_ID);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "allow_frame:%02X %02X %02X %02X %02X disable_frame:%02X %02X %02X %02X %02X",
                 (unsigned)((v_deci >> 8) & 0xFFu),
                 (unsigned)(v_deci & 0xFFu),
                 (unsigned)((i_deci >> 8) & 0xFFu),
                 (unsigned)(i_deci & 0xFFu),
                 CHARGER_CMD_ENABLE,
                 0u, 0u, 0u, 0u,
                 CHARGER_CMD_DISABLE);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "counts tx:%lu rx:%lu txfail:%lu rx_age:%s%lu hw_fault:%d disable_mask:0x%04X",
                 (unsigned long)ccs->tx_count,
                 (unsigned long)ccs->rx_count,
                 (unsigned long)ccs->tx_fail_count,
                 (age_ms == 0xFFFFFFFFu) ? "never/" : "",
                 (unsigned long)((age_ms == 0xFFFFFFFFu) ? 0u : age_ms),
                 cli_charger_hw_fault(ccs),
                 ccs->disable_reason_mask);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "exit_shutdown pending:%d remaining:%u requests:%lu sent:%lu failed:%lu last:%s",
                 ccs->shutdown_pending,
                 (unsigned)ccs->shutdown_frames_remaining,
                 (unsigned long)ccs->shutdown_request_count,
                 (unsigned long)ccs->shutdown_tx_count,
                 (unsigned long)ccs->shutdown_tx_fail_count,
                 cli_hal_status_str(ccs->last_shutdown_status));
        ret |= cli_printline(cli, outline);

        ret |= cli_printline(cli, "timeout_test=TODO send valid frames, stop them, confirm charger shuts output off near 5s");
        ret |= cli_printline(cli, "exit_test: leave charge -> verify three prioritized 00 00 00 00 01 frames; HAL queue success is not charger acknowledgement");
        ret |= cli_printline(cli, "next: state charge -> sniff 0x1806E5F4 -> charger -> bmsok inhibit -> verify BYTE5/data[4]=01");
        return ret;
    }

    if(!strcmp(mode, "charger-battery"))
    {
        uint32_t age_ms = cli_charger_rx_age_ms(ccs);
        bool rx_fresh = (ccs->last_rx_tick != 0u) &&
                        (age_ms <= CHARGER_RX_TIMEOUT_MS) &&
                        !ccs->communication_fail;
        bool voltage_ready = data->voltage_valid && !data->voltage_fault && !data->voltage_fault_latched;
        bool temp_ready = data->temp_valid && !data->temp_fault && !data->temp_fault_latched && !data->temp_charge_stop;
        bool current_ready = data->current_valid && !data->current_fault && !data->current_fault_latched;
        bool charger_clean = rx_fresh && !cli_charger_hw_fault(ccs) &&
                             (ccs->disable_reason_mask == CHARGER_DISABLE_REASON_NONE);
        bool ready = (data->state == STATE_CHARGE) && data->bms_state &&
                     voltage_ready && temp_ready && current_ready && charger_clean;

        snprintf(outline, CLI_LINESZ,
                 "BRINGUP CHARGER_BATTERY verdict=%s state:%s BMS_OK:%d rx_fresh:%d",
                 cli_passblock(ready),
                 ams_state_to_str(data->state),
                 data->bms_state,
                 rx_fresh);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "gates voltage:%d temp:%d current:%d charger_clean:%d rx_age_ms:%lu mask:0x%04X",
                 voltage_ready,
                 temp_ready,
                 current_ready,
                 charger_clean,
                 (unsigned long)((age_ms == 0xFFFFFFFFu) ? 0u : age_ms),
                 ccs->disable_reason_mask);
        ret |= cli_printline(cli, outline);
        ret |= cli_printline(cli, "requires: LV charger CAN proven, safe battery/accumulator path, contactor/charging procedure approved");
        return ret;
    }

    if(!strcmp(mode, "ready"))
    {
        snprintf(outline, CLI_LINESZ,
                 "BRINGUP READY profile_authority:%d supervisor_ready:%d output_inhibit:%d BMS_OK:%d",
                 AMS_PROFILE_BMS_RUNTIME_AUTHORITY_ALLOWED,
                 data->bms_supervisor_ready,
                 data->bms_output_inhibit,
                 data->bms_state);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "counts cells:%u/%u observed (%u physical) temps:%u/%u charge_stop:%d",
                 (unsigned)data->voltage_usable_cell_count,
                 (unsigned)AMS_EXPECTED_CELL_COUNT,
                 (unsigned)AMS_PHYSICAL_SERIES_CELLS,
                 (unsigned)data->temp_usable_sensor_count,
                 (unsigned)AMS_EXPECTED_TEMP_SENSOR_COUNT,
                 data->charge_voltage_stop);
        ret |= cli_printline(cli, outline);
        ret |= cli_printline(cli, "note: this command does not run bmsok release");
        return ret;
    }

    if(!strcmp(mode, "evidence"))
    {
        ret |= cli_printline(cli, "BRINGUP EVIDENCE capture before phase changes:");
        ret |= cli_printline(cli, "Identity and authority: ver; status; bmsok status");
        ret |= cli_printline(cli, "Acquisition: spi health; volt; temp; current; imd status");
        ret |= cli_printline(cli, "Fault evidence: fault; fault resetcause; fault panic; recorder status");
        return ret;
    }

    return cli_result(CLI_RESULT_BAD_ARGS, "Unknown bringup action; use bringup help");
}
