/**
* @file cli_apm.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief apm command: ADBMS2950 pack monitor diagnostics
* @version 0.1
* @date 2023-10-24
*
* @copyright Copyright (c) 2023
*
*/

#include "app/cli/cli_internal.h"
#include <stdio.h>
#include <string.h>

static int get_apm_debug_locked(int argc, char *argv[]);

int get_apm_debug(int argc, char *argv[])
{
    int ret;

    if(!adbms_spi_cli_try_lock())
    {
        return cli_result(CLI_RESULT_BUSY, "ADBMS SPI busy; retry after scan");
    }
    cli_spi_report_begin();
    ret = get_apm_debug_locked(argc, argv);
    adbms_spi_unlock();
    return cli_spi_report_finish(ret);
}

static void cli_apm_resync_smb_tracking(void)
{
    if(!AMS_APM_STANDALONE_EVAL_BENCH) adbms6830_resync_command_counter_tracking(&data->acc.smb);
}

static int get_apm_debug_locked(int argc, char *argv[])
{
    int ret = 0;
    adbms2950_driver_t *apm = &data->acc.apm;
    const adbms2950_spi_debug_t *dbg;
    const adbms2950_health_t *health;
    const adbms2950_calibration_t *calibration;
    const adbms2950_redundant_sample_t *redundant;
    HAL_StatusTypeDef action_status = HAL_OK;
    SPI_HandleTypeDef *hspi = apm->hspi;

    if(!AMS_ENABLE_SERVICE_CLI)
    {
        if((argc >= 2) && (argv[1] != NULL) &&
           strcmp(argv[1], "status") && strcmp(argv[1], "health") &&
           strcmp(argv[1], "help"))
        {
            return cli_service_action_refused("ADBMS2950 service action");
        }
    }

    if((argc >= 2) && (argv[1] != NULL))
    {
        if(!strcmp(argv[1], "help"))
        {
            ret |= cli_printline(cli, "apm status|health              - complete APM diagnostic state");
            ret |= cli_printline(cli, "apm sid|probe                  - identity/transport read");
            ret |= cli_printline(cli, "apm refup                      - verify core/reference readiness");
            ret |= cli_printline(cli, "apm config                     - masked CFGA/CFGB readback");
            ret |= cli_printline(cli, "apm flags                      - decode STAT/FLAG and faults");
            ret |= cli_printline(cli, "apm raw                        - coherent raw core snapshot");
            ret |= cli_printline(cli, "apm sample                     - coherent I1/VB1 sample");
            ret |= cli_printline(cli, "apm redundant                  - I1/I2 and VB1/VB2 cross-check");
            ret |= cli_printline(cli, "apm eeprom                     - COMM/I2C ACK probe at 0x50");
            ret |= cli_printline(cli, "apm scope [sid|sample] [1-100] - bounded repeat/soak");
            ret |= cli_printline(cli, "apm recover                    - bounded APM reinitialization");
            ret |= cli_printline(cli, "apm profile der|eval           - 100uR or 50uR scaling");
            ret |= cli_printline(cli, "apm trace on|off               - SPI previews/counters");
            ret |= cli_printline(cli, "apm clear                      - clear diagnostic counters");
            return ret;
        }
        else if(!strcmp(argv[1], "clear"))
        {
            adbms2950_spi_debug_clear(apm);
            adbms2950_health_clear_counters(apm);
            ret |= cli_printline(cli, "ADBMS2950 SPI and health counters cleared");
        }
        else if(!strcmp(argv[1], "enable") ||
                (!strcmp(argv[1], "trace") && (argc >= 3) &&
                 (argv[2] != NULL) && !strcmp(argv[2], "on")))
        {
            adbms2950_spi_debug_enable(apm, true);
            ret |= cli_printline(cli, "ADBMS2950 SPI trace enabled");
        }
        else if(!strcmp(argv[1], "disable") ||
                (!strcmp(argv[1], "trace") && (argc >= 3) &&
                 (argv[2] != NULL) && !strcmp(argv[2], "off")))
        {
            adbms2950_spi_debug_enable(apm, false);
            ret |= cli_printline(cli, "ADBMS2950 SPI trace disabled");
        }
        else if(!strcmp(argv[1], "trace"))
        {
            ret |= cli_printline(cli, "Usage: apm trace [on|off]");
            return ret;
        }
        else if(!strcmp(argv[1], "probe") || !strcmp(argv[1], "sid"))
        {
            if(cli_adbms_refuse_active_scan("apm sid")) return ret;
            action_status = adbms2950_spi_probe_sid(apm);
            cli_apm_resync_smb_tracking();
            snprintf(outline, CLI_LINESZ, "ADBMS2950 RDSID: %s",
                     cli_hal_status_str(action_status));
            ret |= cli_printline(cli, outline);
        }
        else if(!strcmp(argv[1], "refup"))
        {
            if(cli_adbms_refuse_active_scan("apm refup")) return ret;
            action_status = adbms2950_verify_refup(apm);
            cli_apm_resync_smb_tracking();
            snprintf(outline, CLI_LINESZ, "ADBMS2950 REFUP verification: %s",
                     cli_hal_status_str(action_status));
            ret |= cli_printline(cli, outline);
        }
        else if(!strcmp(argv[1], "config"))
        {
            if(cli_adbms_refuse_active_scan("apm config")) return ret;
            action_status = adbms2950_verify_config_readback(apm);
            cli_apm_resync_smb_tracking();
            snprintf(outline, CLI_LINESZ, "ADBMS2950 config readback: %s",
                     cli_hal_status_str(action_status));
            ret |= cli_printline(cli, outline);
        }
        else if(!strcmp(argv[1], "flags"))
        {
            if(cli_adbms_refuse_active_scan("apm flags")) return ret;
            action_status = adbms2950_read_status(apm);
            if(action_status == HAL_OK) action_status = adbms2950_read_flag(apm);
            cli_apm_resync_smb_tracking();
            snprintf(outline, CLI_LINESZ, "ADBMS2950 STAT+FLAG: %s",
                     cli_hal_status_str(action_status));
            ret |= cli_printline(cli, outline);
        }
        else if(!strcmp(argv[1], "raw"))
        {
            adbms2950_core_snapshot_t snapshot;
            if(cli_adbms_refuse_active_scan("apm raw")) return ret;
            action_status = adbms2950_read_core_snapshot(apm, &snapshot);
            cli_apm_resync_smb_tracking();
            snprintf(outline, CLI_LINESZ,
                     "ADBMS2950 raw snapshot:%s valid:%d CCNT:%u/%u/%u/%u/%u",
                     cli_hal_status_str(action_status), snapshot.valid,
                     snapshot.cfga_ccnt, snapshot.cfgb_ccnt,
                     snapshot.status_ccnt, snapshot.flag_ccnt,
                     snapshot.sid_ccnt);
            ret |= cli_printline(cli, outline);
            ret |= cli_print_hex_preview("APM CFGA:", snapshot.cfga, TX_DATA);
            ret |= cli_print_hex_preview("APM CFGB:", snapshot.cfgb, TX_DATA);
            ret |= cli_print_hex_preview("APM STAT:", snapshot.status, TX_DATA);
            ret |= cli_print_hex_preview("APM FLAG:", snapshot.flag, TX_DATA);
            ret |= cli_print_hex_preview("APM SID:", snapshot.sid, TX_DATA);
        }
        else if(!strcmp(argv[1], "sample"))
        {
            if(cli_adbms_refuse_active_scan("apm sample")) return ret;
            action_status = adbms2950_read_primary_sample(apm,
                                                          osKernelGetTickCount());
            cli_apm_resync_smb_tracking();
            snprintf(outline, CLI_LINESZ,
                     "ADBMS2950 coherent I1/VB1 sample: %s",
                     cli_hal_status_str(action_status));
            ret |= cli_printline(cli, outline);
        }
        else if(!strcmp(argv[1], "profile"))
        {
            adbms2950_calibration_profile_t profile;
            if((argc < 3) || (argv[2] == NULL))
            {
                ret |= cli_printline(cli, "Usage: apm profile [der|eval]");
                return ret;
            }
            if(!strcmp(argv[2], "der"))
                profile = ADBMS2950_CAL_PROFILE_DER_APM;
            else if(!strcmp(argv[2], "eval"))
                profile = ADBMS2950_CAL_PROFILE_EVAL_BASIC;
            else
            {
                ret |= cli_printline(cli, "Usage: apm profile [der|eval]");
                return ret;
            }
            action_status = adbms2950_set_calibration_profile(apm, profile);
            snprintf(outline, CLI_LINESZ,
                     "ADBMS2950 calibration:%s status:%s",
                     adbms2950_calibration_profile_str(profile),
                     cli_hal_status_str(action_status));
            ret |= cli_printline(cli, outline);
        }
        else if(!strcmp(argv[1], "redundant"))
        {
            if(cli_adbms_refuse_active_scan("apm redundant")) return ret;
            action_status = adbms2950_read_redundant_sample(
                apm, osKernelGetTickCount());
            cli_apm_resync_smb_tracking();
            redundant = adbms2950_redundant_sample_get(apm);
            snprintf(outline, CLI_LINESZ,
                     "ADBMS2950 I1/I2+VB1/VB2:%s valid:%d",
                     cli_hal_status_str(action_status),
                     (redundant != NULL) ? redundant->valid : 0);
            ret |= cli_printline(cli, outline);
            if(redundant != NULL)
            {
                snprintf(outline, CLI_LINESZ,
                         "I1:%ld %.3fA I2:%ld %.3fA delta:%.3fA",
                         (long)redundant->i1_raw,
                         (double)redundant->current1_a,
                         (long)redundant->i2_raw,
                         (double)redundant->current2_a,
                         (double)redundant->current_disagreement_a);
                ret |= cli_printline(cli, outline);
                snprintf(outline, CLI_LINESZ,
                         "VB1:%d %.2fV VB2:%d %.2fV delta:%.2fV",
                         (int)redundant->vb1_raw,
                         (double)redundant->pack_voltage1_v,
                         (int)redundant->vb2_raw,
                         (double)redundant->pack_voltage2_v,
                         (double)redundant->pack_voltage_disagreement_v);
                ret |= cli_printline(cli, outline);
            }
        }
        else if(!strcmp(argv[1], "eeprom"))
        {
            adbms2950_i2c_probe_result_t probe;
            if(cli_adbms_refuse_active_scan("apm eeprom")) return ret;
            action_status = adbms2950_i2c_write_probe(apm, 0x50u, 0x00u, &probe);
            cli_apm_resync_smb_tracking();
            snprintf(outline, CLI_LINESZ,
                     "ADBMS2950 EEPROM 0x50:%s addrACK:%d dataACK:%d",
                     cli_hal_status_str(probe.transport_status),
                     probe.address_ack, probe.data_ack);
            ret |= cli_printline(cli, outline);
            ret |= cli_print_hex_preview("preRDCOMM:", probe.pre_rdcomm, TX_DATA);
            ret |= cli_print_hex_preview("postRDCOMM:", probe.post_rdcomm, TX_DATA);
        }
        else if(!strcmp(argv[1], "recover"))
        {
            if(cli_adbms_refuse_active_scan("apm recover")) return ret;
            action_status = adbms2950_recover(
                apm, (AMS_APM_STANDALONE_EVAL_BENCH != 0));
            data->acc.apm_init_status = action_status;
            data->acc.apm_ready = (action_status == HAL_OK);
            cli_apm_resync_smb_tracking();
            snprintf(outline, CLI_LINESZ,
                     "ADBMS2950 recovery reset:%d status:%s",
                     (AMS_APM_STANDALONE_EVAL_BENCH != 0),
                     cli_hal_status_str(action_status));
            ret |= cli_printline(cli, outline);
        }
        else if(!strcmp(argv[1], "scope"))
        {
            uint16_t repeat = 20u;
            uint16_t completed = 0u;
            const char *mode = "sid";
            uint8_t repeat_arg = 2u;
            float min_i = 0.0f, max_i = 0.0f;
            float min_v = 0.0f, max_v = 0.0f;

            if(cli_adbms_refuse_active_scan("apm scope")) return ret;
            if((argc >= 3) && (argv[2] != NULL) &&
               (!strcmp(argv[2], "sid") || !strcmp(argv[2], "sample")))
            {
                mode = argv[2];
                repeat_arg = 3u;
            }
            if((argc > repeat_arg) &&
               !cli_parse_scope_repeat(argv[repeat_arg], &repeat))
            {
                ret |= cli_printline(cli,
                    "Usage: apm scope [sid|sample] [1-100]");
                return ret;
            }
            if((argc == 3) && (repeat_arg == 2u) &&
               !cli_parse_scope_repeat(argv[2], &repeat))
            {
                ret |= cli_printline(cli,
                    "Usage: apm scope [sid|sample] [1-100]");
                return ret;
            }
            for(completed = 0u; completed < repeat; completed++)
            {
                if(!strcmp(mode, "sample"))
                {
                    action_status = adbms2950_read_primary_sample(
                        apm, osKernelGetTickCount());
                    if(action_status == HAL_OK)
                    {
                        const adbms2950_health_t *h = adbms2950_health_get(apm);
                        if(completed == 0u)
                        {
                            min_i = max_i = h->current_a;
                            min_v = max_v = h->pack_voltage_v;
                        }
                        else
                        {
                            if(h->current_a < min_i) min_i = h->current_a;
                            if(h->current_a > max_i) max_i = h->current_a;
                            if(h->pack_voltage_v < min_v) min_v = h->pack_voltage_v;
                            if(h->pack_voltage_v > max_v) max_v = h->pack_voltage_v;
                        }
                    }
                }
                else
                {
                    action_status = adbms2950_spi_probe_sid(apm);
                }
                if(action_status != HAL_OK) break;
            }
            cli_apm_resync_smb_tracking();
            snprintf(outline, CLI_LINESZ,
                     "ADBMS2950 scope %s requested:%u completed:%u status:%s",
                     mode, (unsigned)repeat, (unsigned)completed,
                     cli_hal_status_str(action_status));
            ret |= cli_printline(cli, outline);
            if(!strcmp(mode, "sample") && (completed > 0u))
            {
                snprintf(outline, CLI_LINESZ,
                         "scope range current:%.3f..%.3fA pack:%.2f..%.2fV",
                         (double)min_i, (double)max_i,
                         (double)min_v, (double)max_v);
                ret |= cli_printline(cli, outline);
            }
        }
        else if(strcmp(argv[1], "status") && strcmp(argv[1], "health"))
        {
            ret |= cli_printline(cli, "Usage: apm help");
            return ret;
        }
    }

    dbg = adbms2950_spi_debug_get(apm);
    health = adbms2950_health_get(apm);
    calibration = adbms2950_calibration_get(apm);
    redundant = adbms2950_redundant_sample_get(apm);
    if((dbg == NULL) || (health == NULL) || (calibration == NULL))
    {
        ret |= cli_printline(cli, "ADBMS2950 diagnostics unavailable");
        return ret;
    }

    snprintf(outline, CLI_LINESZ,
             "APM topology:%s selected:%s enabled:%d ready:%d init:%s",
#if AMS_APM_STANDALONE_EVAL_BENCH
             "standalone_eval_1x2950",
#else
             "final_ring_5x6830+1x2950",
#endif
             (apm->string == STRING_B) ? "CS_B" : "CS_A",
             AMS_ENABLE_APM_2950, data->acc.apm_ready,
             cli_hal_status_str(data->acc.apm_init_status));
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "APM safety: ADVISORY_NON_GATING; HV divider build:%d active:%d",
             AMS_APM_ENABLE_HV_DIVIDERS,
             health->hv_dividers_enabled);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "stage:%s reason:%s status:%s init:%d refup:%d/%d cfg:%d",
             adbms2950_stage_str(health->last_stage),
             adbms2950_reason_str(health->last_reason),
             cli_hal_status_str(health->last_status),
             health->initialized, health->refup_valid, health->refup,
             health->config_valid);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "identity sid:%d devid:0x%02X expected:0x%02X DER:%u rev:%u",
             health->sid_valid, health->device_id, ADBMS2950B_DEVICE_ID,
             (unsigned)health->derivative, (unsigned)health->revision);
    ret |= cli_printline(cli, outline);
    ret |= cli_print_hex_preview("SID:", health->sid, RSID);

    snprintf(outline, CLI_LINESZ,
             "STAT valid:%d I1CAL:%d I2CAL:%d I1cont:%d I2cont:%d",
             health->status_valid, health->i1_calibrated,
             health->i2_calibrated, health->i1_continuous_ready,
             health->i2_continuous_ready);
    ret |= cli_printline(cli, outline);
    ret |= cli_print_hex_preview("STAT:", health->raw_status, TX_DATA);
    snprintf(outline, CLI_LINESZ,
             "FLAG valid:%d faultmask:0x%08lX reset:%d ref_fail:%lu",
             health->flag_valid, (unsigned long)health->fault_mask,
             ((health->fault_mask & (1u << 23)) != 0u),
             (unsigned long)health->refup_failure_count);
    ret |= cli_printline(cli, outline);
    ret |= cli_print_hex_preview("FLAG:", health->raw_flag, TX_DATA);

    snprintf(outline, CLI_LINESZ,
             "cfg mismatch CFGA:0x%04X CFGB:0x%04X dividers:%s",
             health->configa_mismatch_ic_mask,
             health->configb_mismatch_ic_mask,
             health->hv_dividers_enabled ? "ON" : "OFF");
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "sample valid:%d I:%d V:%d rawI:%ld %.3fA rawVB:%d %.2fV",
             health->sample_valid, health->current_valid,
             health->pack_voltage_valid, (long)health->i1_raw,
             (double)health->current_a, (int)health->vb1_raw,
             (double)health->pack_voltage_v);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "fresh I1cnt:%u last:%u phase:%u seen:%d advanced:%d age:%lums",
             (unsigned)health->i1_conversion_count,
             (unsigned)health->last_i1_conversion_count,
             (unsigned)health->i1_conversion_phase,
             health->counter_seen, health->counter_advanced,
             (unsigned long)(health->sample_count ?
                 (osKernelGetTickCount() - health->last_update_ms) : 0u));
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "counts sample:%lu fail:%lu PEC:%lu CCmis:%lu stall:%lu reset:%lu",
             (unsigned long)health->sample_count,
             (unsigned long)health->sample_error_count,
             (unsigned long)health->pec_error_count,
             (unsigned long)health->counter_mismatch_count,
             (unsigned long)health->counter_stall_count,
             (unsigned long)health->unexpected_counter_reset_count);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "recovery pass:%lu fail:%lu",
             (unsigned long)health->recovery_count,
             (unsigned long)health->recovery_failure_count);
    ret |= cli_printline(cli, outline);

    if(hspi != NULL)
    {
        snprintf(outline, CLI_LINESZ,
                 "SPI6 CPOL:%s CPHA:%s prescaler:%lu first:%s",
                 cli_spi_polarity_str(hspi->Init.CLKPolarity),
                 cli_spi_phase_str(hspi->Init.CLKPhase),
                 (unsigned long)hspi->Init.BaudRatePrescaler,
                 (hspi->Init.FirstBit == SPI_FIRSTBIT_MSB) ? "MSB" : "LSB");
        ret |= cli_printline(cli, outline);
    }
    else ret |= cli_printline(cli, "SPI handle is NULL");

    snprintf(outline, CLI_LINESZ,
             "spi trace:%d op:%s status:%s tx:%lu rx:%lu err:%lu",
             dbg->enabled, adbms2950_spi_op_str(dbg->last_op),
             cli_hal_status_str(dbg->last_status),
             (unsigned long)dbg->tx_count, (unsigned long)dbg->rx_count,
             (unsigned long)dbg->error_count);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "HAL tx:%s rx:%s xfer:%s PEC pass:0x%04X fail:0x%04X",
             cli_hal_status_str(dbg->last_tx_status),
             cli_hal_status_str(dbg->last_rx_status),
             cli_hal_status_str(dbg->last_xfer_status),
             dbg->last_read_pec_pass_mask, dbg->last_read_pec_fail_mask);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "CCNT seen:0x%04X expect:0x%04X mismatch:0x%04X sticky:0x%04X",
             dbg->cmd_counter_seen_mask, dbg->cmd_counter_expected_mask,
             dbg->cmd_counter_mismatch_mask,
             dbg->sticky_cmd_counter_mismatch_mask);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "CCNT IC0 observed:%u expected:%u resets:0x%04X sticky:0x%04X",
             dbg->last_cmd_counter[0], dbg->expected_cmd_counter[0],
             dbg->unexpected_counter_reset_mask,
             dbg->sticky_unexpected_counter_reset_mask);
    ret |= cli_printline(cli, outline);
    ret |= cli_print_hex_preview("APM TX:", dbg->last_tx_preview,
                                 ADBMS2950_SPI_DEBUG_PREVIEW_BYTES);
    ret |= cli_print_hex_preview("APM RX:", dbg->last_rx_preview,
                                 ADBMS2950_SPI_DEBUG_PREVIEW_BYTES);

    snprintf(outline, CLI_LINESZ,
             "cal:%s shunt:%.1fuOhm gain:%.6f offset:%.3fuV polarity:%d",
             adbms2950_calibration_profile_str(calibration->profile),
             (double)(calibration->shunt_resistance_ohm * 1.0e6f),
             (double)calibration->current_gain,
             (double)calibration->current_offset_uv,
             (int)calibration->current_polarity);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ, "VB ratios VB1:%.3f VB2:%.3f",
             (double)calibration->vb1_divider_ratio,
             (double)calibration->vb2_divider_ratio);
    ret |= cli_printline(cli, outline);
    if(redundant != NULL)
    {
        snprintf(outline, CLI_LINESZ,
                 "redundant valid:%d status:%s dI:%.3fA dV:%.2fV",
                 redundant->valid,
                 cli_hal_status_str(redundant->last_status),
                 (double)redundant->current_disagreement_a,
                 (double)redundant->pack_voltage_disagreement_v);
        ret |= cli_printline(cli, outline);
    }
    return ret;
}
