/**
* @file cli_temps.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief thermistor debug: tempsns, tempbus, the temperature emulator and the stuck-thermistor report
* @version 0.1
* @date 2023-10-24
*
* @copyright Copyright (c) 2023
*
*/

#include "app/cli/cli_internal.h"
#include "logic/cells/thermistor_model.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int get_temperature_sensor_locked(int argc, char *argv[]);
static int get_temp_bus_debug_locked(int argc, char *argv[]);

bool cli_raw_temp_to_values(int16_t raw, float *voltage_out, float *temp_out)
{
    if((voltage_out == NULL) || (temp_out == NULL))
    {
        return false;
    }

    thermistor_result_t result = thermistor_from_adbms_raw(
        raw, THERMISTOR_NOMINAL_VREG_V);
    *voltage_out = result.divider_voltage_v;
    *temp_out = result.valid ? result.temperature_c : 0.0f;
    return result.valid;
}

int cli_print_stuck_thermistor(void)
{
    char segs[NSMBS * 2u + 1u];

    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        segs[seg * 2u] = ' ';
        segs[(seg * 2u) + 1u] = (char)('0' + data->stuck_thermistor.stuck_groups[seg]);
    }
    segs[NSMBS * 2u] = '\0';
    snprintf(outline, CLI_LINESZ,
             "  stuck thermistor selector: warn:%d per SMB:%s (1=S0-7 2=S8-15 4=S16-23)",
             data->stuck_thermistor.warning, segs);
    return cli_printline(cli, outline);
}

static void cli_temp_raw_mv_string(int16_t raw, char *buffer, size_t buffer_size)
{
    int32_t microvolts;
    uint32_t magnitude;

    if((buffer == NULL) || (buffer_size == 0u))
    {
        return;
    }

    /* ADBMS6830 AUX codes use the signed -10000 code offset: a raw code
     * of 0 represents 1.500 V. */
    microvolts = ((int32_t)raw + 10000) * 150;
    magnitude = (microvolts < 0) ? (uint32_t)(-microvolts) : (uint32_t)microvolts;

    snprintf(buffer,
             buffer_size,
             "%s%lu.%03lu",
             (microvolts < 0) ? "-" : "",
             (unsigned long)(magnitude / 1000u),
             (unsigned long)(magnitude % 1000u));
}

static const char *cli_temp_debug_reason(const adbms6830_temp_debug_t *dbg,
                                         uint16_t ic_bit)
{
    if(dbg == NULL)
    {
        return "no_debug_state";
    }
    if(dbg->wrc_status != CELL_OK)
    {
        return "WRCOMM_transport";
    }
    if(dbg->pre_rdcomm_status != CELL_OK)
    {
        return "RDCOMM_pre_transport";
    }
    if((dbg->pre_comm_pec_fail_mask & ic_bit) != 0u)
    {
        return "RDCOMM_pre_PEC";
    }
    if((dbg->pre_comm_counter_mismatch_mask & ic_bit) != 0u)
    {
        return "RDCOMM_pre_counter";
    }
    if((dbg->pre_comm_match_mask & ic_bit) == 0u)
    {
        return "WRCOMM_readback_mismatch";
    }
    if(dbg->stcomm_status != CELL_OK)
    {
        return "STCOMM_transport";
    }
    if(dbg->rdcomm_status != CELL_OK)
    {
        return "RDCOMM_transport";
    }
    if((dbg->comm_pec_fail_mask & ic_bit) != 0u)
    {
        return "RDCOMM_PEC";
    }
    if((dbg->comm_counter_mismatch_mask & ic_bit) != 0u)
    {
        return "RDCOMM_counter";
    }
    if((dbg->comm_transport_valid_mask & ic_bit) == 0u)
    {
        return "RDCOMM_invalid";
    }
    if((dbg->address_ack_mask & ic_bit) == 0u)
    {
        return "ADG728_address_NACK";
    }
    if((dbg->data_ack_mask & ic_bit) == 0u)
    {
        return "ADG728_data_NACK";
    }
    if((dbg->selected_mask & ic_bit) == 0u)
    {
        return "mux_selection_unverified";
    }
    if(dbg->wake_status != CELL_OK)
    {
        return "AUX_wakeup";
    }
    if(dbg->adax_status != CELL_OK)
    {
        return "ADAX_command";
    }
    if(dbg->rdaux_status != CELL_OK)
    {
        return "RDAUXA_transport";
    }
    if((dbg->aux_pec_fail_mask & ic_bit) != 0u)
    {
        return "RDAUXA_PEC";
    }
    if((dbg->aux_counter_mismatch_mask & ic_bit) != 0u)
    {
        return "RDAUXA_counter";
    }
    if((dbg->aux_transport_valid_mask & ic_bit) == 0u)
    {
        return "RDAUXA_invalid";
    }
    if((dbg->aux_code_valid_mask & ic_bit) == 0u)
    {
        return "AUX_invalid_code";
    }
    if((dbg->updated_mask & ic_bit) == 0u)
    {
        return "sample_not_publishable";
    }
    return "none";
}

static int cli_print_temp_debug(const adbms6830_driver_t *smb, uint8_t requested_ic)
{
    int ret = 0;
    const adbms6830_temp_debug_t *dbg;
    uint8_t ic_count;

    if(smb == NULL)
    {
        return cli_printline(cli, "TEMPDBG unavailable: null driver");
    }

    dbg = &smb->temp_debug;
    if(!dbg->valid)
    {
        return cli_printline(cli, "TEMPDBG unavailable: no capture");
    }

    snprintf(outline,
             CLI_LINESZ,
             "TEMPDBG sensor:%u mux:U%u addr:0x%02X switch:%u mask:0x%02X gpio:GPIO%u force_aux:%u",
             (unsigned)dbg->sensor_num,
             (unsigned)(dbg->mux_idx + 2u),
             (unsigned)dbg->mux_address,
             (unsigned)dbg->switch_index,
             (unsigned)dbg->switch_mask,
             (unsigned)(dbg->gpio_channel + 1u),
             dbg->forced_aux_capture ? 1u : 0u);
    ret |= cli_printline(cli, outline);

    snprintf(outline,
             CLI_LINESZ,
             "TEMPDBG mode:explicit_once auto_scan:%u WRCOMM_attempts:1 STCOMM_attempts:%u",
             (unsigned)AMS_ENABLE_AUTO_TEMP_MUX_SCAN,
             dbg->stcomm_attempted ? 1u : 0u);
    ret |= cli_printline(cli, outline);

    snprintf(outline,
             CLI_LINESZ,
             "TEMPDBG stage select:%s WRCOMM:%s preRD:%s STCOMM:%s",
             cli_cell_result_str(dbg->select_status),
             cli_cell_result_str(dbg->wrc_status),
             cli_cell_result_str(dbg->pre_rdcomm_status),
             cli_cell_result_str(dbg->stcomm_status));
    ret |= cli_printline(cli, outline);
    snprintf(outline,
             CLI_LINESZ,
             "TEMPDBG stage postRD:%s ADAX:%s RDAUXA:%s overall:%s",
             cli_cell_result_str(dbg->rdcomm_status),
             cli_cell_result_str(dbg->adax_status),
             cli_cell_result_str(dbg->rdaux_status),
             cli_cell_result_str(dbg->overall_status));
    ret |= cli_printline(cli, outline);

    snprintf(outline,
             CLI_LINESZ,
             "TEMPDBG pre exp:%04X pecP:%04X pecF:%04X ctr:%04X match:%04X",
             dbg->expected_ic_mask,
             dbg->pre_comm_pec_pass_mask,
             dbg->pre_comm_pec_fail_mask,
             dbg->pre_comm_counter_mismatch_mask,
             dbg->pre_comm_match_mask);
    ret |= cli_printline(cli, outline);

    snprintf(outline,
             CLI_LINESZ,
             "TEMPDBG post pecP:%04X pecF:%04X ctr:%04X valid:%04X addrACK:%04X dataACK:%04X ack:%04X",
             dbg->comm_pec_pass_mask,
             dbg->comm_pec_fail_mask,
             dbg->comm_counter_mismatch_mask,
             dbg->comm_transport_valid_mask,
             dbg->address_ack_mask,
             dbg->data_ack_mask,
             dbg->acknowledged_mask);
    ret |= cli_printline(cli, outline);

    snprintf(outline,
             CLI_LINESZ,
             "TEMPDBG aux pecP:%04X pecF:%04X ctr:%04X valid:%04X code:%04X selected:%04X updated:%04X",
             dbg->aux_pec_pass_mask,
             dbg->aux_pec_fail_mask,
             dbg->aux_counter_mismatch_mask,
             dbg->aux_transport_valid_mask,
             dbg->aux_code_valid_mask,
             dbg->selected_mask,
             dbg->updated_mask);
    ret |= cli_printline(cli, outline);

    ic_count = smb_ic_count(smb);
    if(requested_ic >= ic_count)
    {
        requested_ic = 0u;
    }

    {
        const uint8_t *tx = dbg->wrcomm_payload[requested_ic];
        const uint8_t *pre = dbg->pre_rdcomm_packet[requested_ic];
        const uint8_t *comm = dbg->rdcomm_packet[requested_ic];
        uint16_t ic_bit = (uint16_t)(1u << requested_ic);

        snprintf(outline,
                 CLI_LINESZ,
                 "TEMPDBG IC%u WRCOMM_TX:%02X %02X %02X %02X %02X %02X",
                 (unsigned)requested_ic,
                 tx[0], tx[1], tx[2], tx[3], tx[4], tx[5]);
        ret |= cli_printline(cli, outline);

        snprintf(outline,
                 CLI_LINESZ,
                 "TEMPDBG IC%u preRDCOMM:%02X %02X %02X %02X %02X %02X %02X %02X",
                 (unsigned)requested_ic,
                 pre[0], pre[1], pre[2], pre[3],
                 pre[4], pre[5], pre[6], pre[7]);
        ret |= cli_printline(cli, outline);

        snprintf(outline,
                 CLI_LINESZ,
                 "TEMPDBG IC%u postRDCOMM:%02X %02X %02X %02X %02X %02X %02X %02X reason:%s",
                 (unsigned)requested_ic,
                 comm[0], comm[1], comm[2], comm[3],
                 comm[4], comm[5], comm[6], comm[7],
                 cli_temp_debug_reason(dbg, ic_bit));
        ret |= cli_printline(cli, outline);

        snprintf(outline,
                 CLI_LINESZ,
                 "TEMPDBG IC%u POST slots [I:%X F:%X D:%02X] [I:%X F:%X D:%02X] [I:%X F:%X D:%02X]",
                 (unsigned)requested_ic,
                 (unsigned)(comm[0] >> 4u), (unsigned)(comm[0] & 0x0Fu), comm[1],
                 (unsigned)(comm[2] >> 4u), (unsigned)(comm[2] & 0x0Fu), comm[3],
                 (unsigned)(comm[4] >> 4u), (unsigned)(comm[4] & 0x0Fu), comm[5]);
        ret |= cli_printline(cli, outline);
    }

    {
        const uint8_t *aux = dbg->rdaux_packet[requested_ic];
        int16_t raw_gpio[3];
        char mv0[20];
        char mv1[20];
        char mv2[20];

        raw_gpio[0] = (int16_t)((uint16_t)aux[0] | ((uint16_t)aux[1] << 8u));
        raw_gpio[1] = (int16_t)((uint16_t)aux[2] | ((uint16_t)aux[3] << 8u));
        raw_gpio[2] = (int16_t)((uint16_t)aux[4] | ((uint16_t)aux[5] << 8u));
        cli_temp_raw_mv_string(raw_gpio[0], mv0, sizeof(mv0));
        cli_temp_raw_mv_string(raw_gpio[1], mv1, sizeof(mv1));
        cli_temp_raw_mv_string(raw_gpio[2], mv2, sizeof(mv2));

        snprintf(outline,
                 CLI_LINESZ,
                 "TEMPDBG IC%u RDAUXA:%02X %02X %02X %02X %02X %02X %02X %02X",
                 (unsigned)requested_ic,
                 aux[0], aux[1], aux[2], aux[3],
                 aux[4], aux[5], aux[6], aux[7]);
        ret |= cli_printline(cli, outline);

        snprintf(outline,
                 CLI_LINESZ,
                 "TEMPDBG IC%u GPIO1:%d/%smV GPIO2:%d/%smV GPIO3:%d/%smV",
                 (unsigned)requested_ic,
                 (int)raw_gpio[0], mv0,
                 (int)raw_gpio[1], mv1,
                 (int)raw_gpio[2], mv2);
        ret |= cli_printline(cli, outline);
    }

    if((dbg->select_status != CELL_OK) &&
       (dbg->rdaux_status == CELL_OK))
    {
        ret |= cli_printline(
            cli,
            "TEMPDBG raw AUX captured after failed select; channel identity not trusted");
    }

    return ret;
}

int get_temperature_sensor(int argc, char *argv[])
{
    if(!cli_service_inhibited())return cli_printline(cli,"REFUSED: tempsns requires START/inhibit");
    int ret;

    if(!adbms_spi_cli_try_lock())
    {
        return cli_printline(cli, "ADBMS SPI busy; retry after scan");
    }
    cli_spi_report_begin();
    ret = get_temperature_sensor_locked(argc, argv);
    adbms_spi_unlock();
    return cli_spi_report_finish(ret);
}

static int get_temperature_sensor_locked(int argc, char *argv[])
{
    int ret = 0;
    adbms6830_driver_t *smb = &data->acc.smb;

    /* Validate argument count */
    if (argc != 3)
    {
        ret |= cli_printline(cli, "Usage: tempsns <ic> <sensor 0-23>");
        return ret;
    }

    uint8_t ic_count = smb_ic_count(smb);
    int ic;
    int sensor;

    /* Reject partial strings (for example "1x") and overflow instead of
     * silently treating malformed service input as channel zero. */
    if(!cli_parse_int_range(argv[1], 0, (int)ic_count - 1, &ic))
    {
        snprintf(outline, CLI_LINESZ, "Error: ic must be 0 to %u", (unsigned)((ic_count > 0u) ? (ic_count - 1u) : 0u));
        ret |= cli_printline(cli, outline);
        return ret;
    }

    if(!cli_parse_int_range(argv[2], 0, NTEMPS - 1, &sensor))
    {
        ret |= cli_printline(cli, "Error: sensor out of range");
        return ret;
    }

    /* Capture every stage, including raw AUX data even if the mux write
     * NACKs. A forced sample is diagnostic only and never becomes usable. */
    cell_result_t capture_status =
        adbms6830_temp_debug_capture(smb, (uint8_t)sensor, true);

    ret |= cli_print_temp_debug(smb, (uint8_t)ic);

    /* Read back the raw value and convert only when the strict path updated
     * the requested sensor under an acknowledged mux selection. */
    uint32_t sensor_bit = (uint32_t)(1UL << (uint8_t)sensor);
    uint16_t ic_bit = (uint16_t)(1u << (uint8_t)ic);
    bool publishable = (capture_status == CELL_OK) &&
                       ((smb->temp_debug.updated_mask & ic_bit) != 0u) &&
                       ((smb->last_temp_updated_mask[ic] & sensor_bit) != 0u);

    if(publishable)
    {
        float volt = 0.0f;
        float T = 0.0f;
        int16_t raw = smb->ics[ic].temp.raw[sensor];

        if(cli_raw_temp_to_values(raw, &volt, &T))
        {
            int whole;
            int decimal;
            int T_whole;
            int T_decimal;

            cli_fixed3(volt, &whole, &decimal);
            cli_fixed1(T, &T_whole, &T_decimal);
            snprintf(outline,
                     CLI_LINESZ,
                     "SMB %d | Sensor %d: raw:%d %d.%03d V, %d.%d C VALID",
                     ic,
                     sensor,
                     raw,
                     whole,
                     decimal,
                     T_whole,
                     T_decimal);
        }
        else
        {
            snprintf(outline,
                     CLI_LINESZ,
                     "SMB %d | Sensor %d: raw:%d conversion_invalid",
                     ic,
                     sensor,
                     raw);
        }
    }
    else
    {
        snprintf(outline,
                 CLI_LINESZ,
                 "SMB %d | Sensor %d: UNAVAILABLE (see TEMPDBG reason above)",
                 ic,
                 sensor);
    }

    ret |= cli_printline(cli, outline);
    return ret;
}

static const char *cli_temp_bus_level(int16_t raw, bool valid)
{
    int32_t microvolts;

    if(!valid)
    {
        return "INVALID";
    }

    microvolts = ((int32_t)raw + 10000) * 150;
    if(microvolts >= 4000000)
    {
        return "HIGH";
    }
    if(microvolts <= 500000)
    {
        return "LOW";
    }
    return "MID";
}

int get_temp_bus_debug(int argc, char *argv[])
{
    if(!cli_service_inhibited())return cli_printline(cli,"REFUSED: tempbus requires START/inhibit");
    if(argc>=2 && !strcmp(argv[1],"scan"))return cli_printline(cli,"REFUSED: full tempbus scan needs parked acquisition");
    int ret;

    if(!adbms_spi_cli_try_lock())
    {
        return cli_printline(cli, "ADBMS SPI busy; retry after scan");
    }
    cli_spi_report_begin();
    ret = get_temp_bus_debug_locked(argc, argv);
    adbms_spi_unlock();
    return cli_spi_report_finish(ret);
}

static int get_temp_bus_debug_locked(int argc, char *argv[])
{
    int ret = 0;
    adbms6830_driver_t *smb = &data->acc.smb;
    uint8_t ic_count;

    if((argc != 2) || (argv[1] == NULL))
    {
        return cli_printline(cli, "Usage: tempbus [idle|scan]");
    }

    if(!strcmp(argv[1], "idle"))
    {
        adbms6830_temp_bus_debug_t *dbg;
        cell_result_t status;

        status = adbms6830_temp_bus_idle_capture(smb);
        dbg = &smb->temp_bus_debug;

        snprintf(outline,
                 CLI_LINESZ,
                 "TEMPBUS idle non_driving:1 WRCOMM:0 STCOMM:0 auto_scan:%u overall:%s",
                 (unsigned)AMS_ENABLE_AUTO_TEMP_MUX_SCAN,
                 cli_cell_result_str(status));
        ret |= cli_printline(cli, outline);

        snprintf(outline,
                 CLI_LINESZ,
                 "TEMPBUS stage wake:%s ADAX_ALL:%s RDAUXB:%s",
                 cli_cell_result_str(dbg->wake_status),
                 cli_cell_result_str(dbg->adax_status),
                 cli_cell_result_str(dbg->rdauxb_status));
        ret |= cli_printline(cli, outline);

        snprintf(outline,
                 CLI_LINESZ,
                 "TEMPBUS masks exp:%04X pecP:%04X pecF:%04X ctr:%04X valid:%04X G4:%04X G5:%04X",
                 dbg->expected_ic_mask,
                 dbg->pec_pass_mask,
                 dbg->pec_fail_mask,
                 dbg->counter_mismatch_mask,
                 dbg->transport_valid_mask,
                 dbg->gpio4_code_valid_mask,
                 dbg->gpio5_code_valid_mask);
        ret |= cli_printline(cli, outline);

        ic_count = smb_ic_count(smb);
        for(uint8_t ic = 0u; ic < ic_count; ic++)
        {
            uint16_t bit = (uint16_t)(1u << ic);
            const uint8_t *packet = dbg->rdauxb_packet[ic];
            char gpio4_mv[20];
            char gpio5_mv[20];
            bool gpio4_valid = (dbg->gpio4_code_valid_mask & bit) != 0u;
            bool gpio5_valid = (dbg->gpio5_code_valid_mask & bit) != 0u;

            cli_temp_raw_mv_string(dbg->gpio4_raw[ic], gpio4_mv, sizeof(gpio4_mv));
            cli_temp_raw_mv_string(dbg->gpio5_raw[ic], gpio5_mv, sizeof(gpio5_mv));

            snprintf(outline,
                     CLI_LINESZ,
                     "TEMPBUS IC%u RDAUXB:%02X %02X %02X %02X %02X %02X %02X %02X",
                     (unsigned)ic,
                     packet[0], packet[1], packet[2], packet[3],
                     packet[4], packet[5], packet[6], packet[7]);
            ret |= cli_printline(cli, outline);

            snprintf(outline,
                     CLI_LINESZ,
                     "TEMPBUS IC%u GPIO4/SDA raw:%d %smV %s | GPIO5/SCL raw:%d %smV %s",
                     (unsigned)ic,
                     (int)dbg->gpio4_raw[ic],
                     gpio4_mv,
                     cli_temp_bus_level(dbg->gpio4_raw[ic], gpio4_valid),
                     (int)dbg->gpio5_raw[ic],
                     gpio5_mv,
                     cli_temp_bus_level(dbg->gpio5_raw[ic], gpio5_valid));
            ret |= cli_printline(cli, outline);
        }

        ret |= cli_printline(
            cli,
            "TEMPBUS note: idle HIGH proves pull-ups/continuity only; it does not prove the ADBMS6830 can pull the lines LOW");
        return ret;
    }

    if(!strcmp(argv[1], "scan"))
    {
#if !AMS_ENABLE_SERVICE_CLI
        return cli_service_action_refused("temperature-bus address scan");
#else
        adbms6830_temp_bus_scan_t *scan;
        cell_result_t status;

        status = adbms6830_temp_bus_scan_capture(smb);
        scan = &smb->temp_bus_scan;
        ic_count = smb_ic_count(smb);

        snprintf(outline,
                 CLI_LINESZ,
                 "TEMPBUS scan active:1 range:0x%02X-0x%02X data:0x%02X all_switches_open:1 auto_scan:%u transport_overall:%s",
                 scan->first_address,
                 (unsigned)(scan->first_address + scan->address_count - 1u),
                 scan->data_byte,
                 (unsigned)AMS_ENABLE_AUTO_TEMP_MUX_SCAN,
                 cli_cell_result_str(status));
        ret |= cli_printline(cli, outline);

        snprintf(outline,
                 CLI_LINESZ,
                 "TEMPBUS scan exp:%04X any_address_ack_bitmap:0x%02X full_write_ack_bitmap:0x%02X",
                 scan->expected_ic_mask,
                 scan->any_ack_address_bitmap,
                 scan->full_ack_address_bitmap);
        ret |= cli_printline(cli, outline);

        for(uint8_t index = 0u;
            index < ADBMS6830_TEMP_BUS_SCAN_ADDRESS_COUNT;
            index++)
        {
            uint8_t address = (uint8_t)(scan->first_address + index);
            const char *result;

            if(scan->acknowledged_mask[index] == scan->expected_ic_mask)
            {
                result = "ACK";
            }
            else if(scan->address_ack_mask[index] != 0u)
            {
                result = "PARTIAL_OR_DATA_NACK";
            }
            else
            {
                result = "ADDRESS_NACK";
            }

            snprintf(outline,
                     CLI_LINESZ,
                     "TEMPBUS addr:0x%02X transport:%s probe:%s WRCOMM:%s preRD:%s STCOMM:%s postRD:%s result:%s",
                     address,
                     cli_cell_result_str(scan->transport_status[index]),
                     cli_cell_result_str(scan->probe_status[index]),
                     cli_cell_result_str(scan->wrc_status[index]),
                     cli_cell_result_str(scan->pre_rdcomm_status[index]),
                     cli_cell_result_str(scan->stcomm_status[index]),
                     cli_cell_result_str(scan->rdcomm_status[index]),
                     result);
            ret |= cli_printline(cli, outline);

            snprintf(outline,
                     CLI_LINESZ,
                     "TEMPBUS addr:0x%02X masks preMatch:%04X pecP:%04X pecF:%04X ctr:%04X valid:%04X addrACK:%04X dataACK:%04X fullACK:%04X",
                     address,
                     scan->pre_comm_match_mask[index],
                     scan->comm_pec_pass_mask[index],
                     scan->comm_pec_fail_mask[index],
                     scan->comm_counter_mismatch_mask[index],
                     scan->comm_transport_valid_mask[index],
                     scan->address_ack_mask[index],
                     scan->data_ack_mask[index],
                     scan->acknowledged_mask[index]);
            ret |= cli_printline(cli, outline);

            for(uint8_t ic = 0u; ic < ic_count; ic++)
            {
                const uint8_t *packet = scan->rdcomm_packet[index][ic];

                snprintf(outline,
                         CLI_LINESZ,
                         "TEMPBUS addr:0x%02X IC%u RDCOMM:%02X %02X %02X %02X %02X %02X %02X %02X",
                         address,
                         (unsigned)ic,
                         packet[0], packet[1], packet[2], packet[3],
                         packet[4], packet[5], packet[6], packet[7]);
                ret |= cli_printline(cli, outline);
            }
        }

        ret |= cli_printline(
            cli,
            "TEMPBUS scan note: writes 0x00 to 0x4C-0x4F, opens all mux switches, publishes no temperature, and invalidates cached mux selections");
        return ret;
#endif
    }

    return cli_printline(cli, "Usage: tempbus [idle|scan]");
}

int cli_run_temperature_emulator(int argc, char *argv[])
{
    static const int preset_c[] = {-20, 0, 25, 60, 100, 120};
    int single_temp = 0;
    bool one = false;
    int ret = 0;

    if((argc >= 3) && (argv[2] != NULL))
    {
        if(!cli_parse_int_range(argv[2], -20, 120, &single_temp))
        {
            return cli_printline(cli, "Usage: spi tempemu [temperature_C -20..120]");
        }
        one = true;
    }

    ret |= cli_printline(cli,
        "TEMP_EMU software-only: thermistor forward model -> ADBMS raw -> production inverse LUT");
    size_t count = one ? 1u : (sizeof(preset_c) / sizeof(preset_c[0]));
    for(size_t index = 0u; index < count; index++)
    {
        int input_c = one ? single_temp : preset_c[index];
        int16_t raw = 0;
        bool encoded = thermistor_adbms_raw_from_temperature_c(
            (float)input_c,
            THERMISTOR_NOMINAL_VREG_V,
            &raw);
        thermistor_result_t decoded = encoded ?
            thermistor_from_adbms_raw(raw, THERMISTOR_NOMINAL_VREG_V) :
            thermistor_from_adbms_raw(THERMISTOR_ADBMS_CLEAR_CODE,
                                      THERMISTOR_NOMINAL_VREG_V);
        int decoded_deci = decoded.valid ?
            cli_scaled_int(decoded.temperature_c, 10) : 0;
        int voltage_mv = decoded.valid ?
            cli_scaled_int(decoded.divider_voltage_v, 1000) : 0;
        int decoded_abs = (decoded_deci < 0) ? -decoded_deci : decoded_deci;
        char decoded_c[16];
        (void)snprintf(decoded_c, sizeof(decoded_c), "%s%d.%d",
                       (decoded_deci < 0) ? "-" : "",
                       decoded_abs / 10,
                       decoded_abs % 10);

        snprintf(outline, CLI_LINESZ,
                 "TEMP_EMU input:%dC encoded:%d raw:%d voltage:%dmV decoded:%sC status:%s valid:%d",
                 input_c,
                 encoded,
                 (int)raw,
                 voltage_mv,
                 decoded_c,
                 thermistor_status_str(decoded.status),
                 decoded.valid);
        ret |= cli_printline(cli, outline);
    }

    const int16_t fault_raw[] =
    {
        THERMISTOR_ADBMS_CLEAR_CODE,
        THERMISTOR_ADBMS_RESET_CODE,
        (int16_t)-10000,
        (int16_t)23000
    };
    const char *fault_name[] = {"clear_sentinel", "reset_sentinel", "open_like", "short_like"};
    for(size_t index = 0u; index < (sizeof(fault_raw) / sizeof(fault_raw[0])); index++)
    {
        thermistor_result_t result =
            thermistor_from_adbms_raw(fault_raw[index], THERMISTOR_NOMINAL_VREG_V);
        snprintf(outline, CLI_LINESZ,
                 "TEMP_EMU fault:%s raw:%d status:%s valid:%d",
                 fault_name[index],
                 (int)fault_raw[index],
                 thermistor_status_str(result.status),
                 result.valid);
        ret |= cli_printline(cli, outline);
    }

    uint8_t route_failures = 0u;
    for(uint8_t sensor = 0u; sensor < ADBMS6830_TEMP_SENSOR_COUNT; sensor++)
    {
        adbms6830_temp_route_t route;
        bool route_ok = adbms6830_temp_sensor_route(sensor, &route);
        bool expected = route_ok &&
                        (route.mux_idx == (sensor / 8u)) &&
                        (route.mux_address == (uint8_t)(0x4Cu + (sensor / 8u))) &&
                        (route.switch_index == (sensor % 8u)) &&
                        (route.switch_mask == (uint8_t)(1u << (sensor % 8u))) &&
                        (route.gpio_channel == (sensor / 8u));
        if(!expected)
        {
            route_failures++;
        }
        snprintf(outline, CLI_LINESZ,
                 "TEMP_EMU_ROUTE,sensor,%u,mux,%u,addr,0x%02X,switch,%u,mask,0x%02X,gpio,%u,result,%s",
                 (unsigned)sensor,
                 route_ok ? (unsigned)route.mux_idx : 0u,
                 route_ok ? (unsigned)route.mux_address : 0u,
                 route_ok ? (unsigned)route.switch_index : 0u,
                 route_ok ? (unsigned)route.switch_mask : 0u,
                 route_ok ? (unsigned)(route.gpio_channel + 1u) : 0u,
                 expected ? "PASS" : "FAIL");
        ret |= cli_printline(cli, outline);
    }

    uint8_t ack_packet[RX_DATA] = {0};
    ack_packet[0] = 0x67u; /* START + slave ACK */
    ack_packet[2] = 0x77u; /* blank/SDA high + slave ACK (real hardware) */
    bool ack_high_ok = adbms6830_comm_write_acknowledged(ack_packet);
    ack_packet[2] = 0x07u; /* blank/SDA low + slave ACK (also valid) */
    bool ack_low_ok = adbms6830_comm_write_acknowledged(ack_packet);
    ack_packet[0] = 0x6Fu; /* synthetic address NACK */
    bool address_nack_rejected =
        !adbms6830_comm_write_acknowledged(ack_packet);
    ack_packet[0] = 0x67u;
    ack_packet[2] = 0x7Fu; /* blank/SDA high + synthetic data NACK */
    bool data_nack_rejected =
        !adbms6830_comm_write_acknowledged(ack_packet);
    snprintf(outline, CLI_LINESZ,
             "TEMP_EMU_ACK,ack_high,%s,ack_low,%s,address_nack_rejected,%s,data_nack_rejected,%s",
             ack_high_ok ? "PASS" : "FAIL",
             ack_low_ok ? "PASS" : "FAIL",
             address_nack_rejected ? "PASS" : "FAIL",
             data_nack_rejected ? "PASS" : "FAIL");
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "TEMP_EMU_CHAIN,mux0,ACK,mux1,NACK,mux2,ACK,publishable_mux_mask,0x%02X,route_failures,%u",
             0x05u,
             (unsigned)route_failures);
    ret |= cli_printline(cli, outline);
    ret |= cli_printline(cli,
        "TEMP_EMU stale/open/short/NACK cases remain non-publishable; one failed mux must not relabel previous AUX data");
    ret |= cli_printline(cli,
        "TEMP_EMU does not drive WRCOMM/STCOMM and does not replace physical ACK or resistor-rework validation");
    return ret;
}
