/**
* @file cli_common.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief parsing and formatting helpers, the SPI report buffer and the shared refusals
* @version 0.1
* @date 2023-10-24
*
* @copyright Copyright (c) 2023
*
*/

#include "app/cli/cli_internal.h"
#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* UART output from SPI/APM service commands is formatted while the bus is
 * owned, then transmitted only after unlock. Bounded overflow is explicit. */
#define CLI_SPI_REPORT_BUFFER_BYTES 16384u
static char cli_spi_report_buffer[CLI_SPI_REPORT_BUFFER_BYTES];

int cli_result(int result, const char *message)
{
    (void)cli_printline(cli, (char *)message);
    return result;
}

int cli_hardware_outcome(HAL_StatusTypeDef status)
{
    if(status == HAL_OK)
        return HAL_OK;
    return status == HAL_BUSY ? CLI_RESULT_BUSY : CLI_RESULT_HW_ERROR;
}

void cli_spi_report_begin(void)
{
    cli->report_buffer = cli_spi_report_buffer;
    cli->report_capacity = sizeof(cli_spi_report_buffer);
    cli->report_used = 0u;
    cli->report_truncated = false;
}

static int cli_spi_report_flush(void)
{
    size_t used = cli->report_used;
    bool truncated = cli->report_truncated;
    size_t pos = 0u;
    int ret = 0;

    cli->report_buffer = NULL;
    cli->report_capacity = 0u;
    cli->report_used = 0u;
    cli->report_truncated = false;
    while(pos < used && !cli->report_cancel)
    {
        char *line = &cli_spi_report_buffer[pos];
        size_t length = cli_bounded_strlen(line, CLI_LINESZ - 1u);
        ret |= cli_printline(cli, line);
        pos += length + 1u;
    }
    if(truncated)
    {
        return cli_result(CLI_RESULT_TRUNCATED, "SPI report truncated; use narrower command");
    }
    return ret;
}

int cli_spi_report_finish(int result)
{
    int delivery=cli_spi_report_flush();
    return delivery == HAL_OK ? result : delivery;
}

int cli_service_action_refused(const char *action)
{
#if AMS_ENABLE_SERVICE_CLI
    (void)action;
    return 0;
#else
    snprintf(outline, CLI_LINESZ,
             "%s refused: service CLI is compiled out (use AMS_HW_BRINGUP=1 or AMS_ENABLE_SERVICE_CLI=1 on a controlled bench)",
             (action != NULL) ? action : "service action");
    return cli_printline(cli, outline);
#endif
}

char *state_str[] =
{
    "NULL",
    "start",
    "charge",
    "discharge",
    "balance",
    "error"
};

const char *ams_state_to_str(state_t state)
{
    size_t count = sizeof(state_str) / sizeof(state_str[0]);

    if((size_t)state >= count)
    {
        return "invalid";
    }

    return state_str[state];
}

uint8_t smb_ic_count(const adbms6830_driver_t *smb)
{
    if((smb == NULL) || (smb->num_ics <= 0))
    {
        return 0u;
    }

    return (smb->num_ics > NSMBS) ? (uint8_t)NSMBS : (uint8_t)smb->num_ics;
}

bool cli_parse_int_range(const char *arg, int min_value, int max_value, int *value_out)
{
    char *end = NULL;
    long parsed;

    if((arg == NULL) || (value_out == NULL) || (min_value > max_value))
    {
        return false;
    }

    errno = 0;
    parsed = strtol(arg, &end, 10);
    if((errno == ERANGE) || (end == arg) || (*end != '\0') ||
       (parsed < (long)min_value) || (parsed > (long)max_value))
    {
        return false;
    }

    *value_out = (int)parsed;
    return true;
}

int cli_scaled_int(float value, int scale)
{
    double scaled;

    if(!isfinite(value) || (scale <= 0))
    {
        return 0;
    }

    scaled = round((double)value * (double)scale);
    if(scaled >= (double)INT_MAX)
    {
        return INT_MAX;
    }
    if(scaled <= (double)INT_MIN)
    {
        return INT_MIN;
    }

    return (int)scaled;
}

void cli_fixed1(float value, int *whole, int *decimal)
{
    if((whole == NULL) || (decimal == NULL))
    {
        return;
    }

    int scaled = cli_scaled_int(value, 10);
    *whole = scaled / 10;
    *decimal = abs(scaled % 10);
}

void cli_fixed3(float value, int *whole, int *decimal)
{
    if((whole == NULL) || (decimal == NULL))
    {
        return;
    }

    int scaled = cli_scaled_int(value, 1000);
    *whole = scaled / 1000;
    *decimal = abs(scaled % 1000);
}

const char *cli_hal_status_str(HAL_StatusTypeDef status)
{
    switch(status)
    {
    case HAL_OK:      return "OK";
    case HAL_ERROR:   return "ERROR";
    case HAL_BUSY:    return "BUSY";
    case HAL_TIMEOUT: return "TIMEOUT";
    default:          return "UNKNOWN";
    }
}

const char *cli_spi_polarity_str(uint32_t polarity)
{
    return (polarity == SPI_POLARITY_HIGH) ? "HIGH" : "LOW";
}

const char *cli_spi_phase_str(uint32_t phase)
{
    return (phase == SPI_PHASE_2EDGE) ? "2EDGE" : "1EDGE";
}

int cli_print_hex_preview(const char *label, const uint8_t *buf, uint16_t len)
{
    char hexbuf[72];
    size_t off = 0u;
    uint16_t count;

    if((label == NULL) || (buf == NULL))
    {
        return cli_printline(cli, "hex preview unavailable");
    }

    count = (len > ADBMS6830_SPI_DEBUG_PREVIEW_BYTES) ? ADBMS6830_SPI_DEBUG_PREVIEW_BYTES : len;
    off += (size_t)snprintf(hexbuf + off, sizeof(hexbuf) - off, "%s", label);
    for(uint16_t i = 0u; (i < count) && (off < sizeof(hexbuf)); i++)
    {
        off += (size_t)snprintf(hexbuf + off, sizeof(hexbuf) - off, " %02X", buf[i]);
    }

    return cli_printline(cli, hexbuf);
}

void cli_microvolts_mv_string(int32_t microvolts,
                                 char *buffer,
                                 size_t buffer_size)
{
    uint32_t magnitude;

    if((buffer == NULL) || (buffer_size == 0u))
    {
        return;
    }

    magnitude = (microvolts < 0) ? (uint32_t)(-microvolts) :
                                   (uint32_t)microvolts;
    snprintf(buffer,
             buffer_size,
             "%s%lu.%03lu",
             (microvolts < 0) ? "-" : "",
             (unsigned long)(magnitude / 1000u),
             (unsigned long)(magnitude % 1000u));
}

static bool cli_adbms_scan_busy(void)
{
    return (data != NULL) && data->adbms_scan_active;
}

bool cli_adbms_refuse_active_scan(const char *name)
{
    if(!cli_adbms_scan_busy())
    {
        return false;
    }

    snprintf(outline, CLI_LINESZ,
             "%s refused: ADBMS task scan active, retry after current scan",
             (name != NULL) ? name : "ADBMS command");
    (void)cli_printline(cli, outline);
    return true;
}

bool cli_parse_adbms_string(const char *arg, adbms_string *string_out)
{
    if((arg == NULL) || (string_out == NULL))
    {
        return false;
    }

    if((!strcmp(arg, "a")) || (!strcmp(arg, "A")) ||
       (!strcmp(arg, "cs_a")) || (!strcmp(arg, "CSA")) ||
       (!strcmp(arg, "stringa")))
    {
        *string_out = STRING_A;
        return true;
    }

    if((!strcmp(arg, "b")) || (!strcmp(arg, "B")) ||
       (!strcmp(arg, "cs_b")) || (!strcmp(arg, "CSB")) ||
       (!strcmp(arg, "stringb")))
    {
        *string_out = STRING_B;
        return true;
    }

    return false;
}

const char *cli_adbms_string_str(adbms_string string)
{
    return (string == STRING_A) ? "CS_A" : "CS_B";
}

bool cli_parse_scope_repeat(const char *arg, uint16_t *repeat_out)
{
    int parsed;

    if((arg == NULL) || (repeat_out == NULL))
    {
        return false;
    }

    if(!cli_parse_int_range(arg, 1, 100, &parsed))
    {
        return false;
    }

    *repeat_out = (uint16_t)parsed;
    return true;
}

bool cli_parse_u16_range(const char *arg, uint16_t minimum,
                         uint16_t maximum, uint16_t *value_out)
{
    int parsed;

    if((arg == NULL) || (value_out == NULL) || (minimum > maximum))
    {
        return false;
    }
    if(!cli_parse_int_range(arg, (int)minimum, (int)maximum, &parsed))
    {
        return false;
    }
    *value_out = (uint16_t)parsed;
    return true;
}

const char *cli_voltage_mode_str(void)
{
    if(AMS_VOLTAGE_MODE == AMS_VOLTAGE_MODE_C_ONLY_MVP)
    {
        return "C_ONLY_MVP";
    }
    else
    {
        return "REDUNDANT_CS";
    }
}

bool cli_service_inhibited(void)
{
    return data && data->state==STATE_START && data->bms_output_inhibit &&
           !data->bms_state && !data->state_transition_in_progress;
}
