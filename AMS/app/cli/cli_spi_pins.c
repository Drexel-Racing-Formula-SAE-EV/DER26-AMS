/**
* @file cli_spi_pins.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief spi pins, onboard, cs and cspins: pin report and chip-select tests
* @version 0.1
* @date 2023-10-24
*
* @copyright Copyright (c) 2023
*
*/

#include "app/cli/cli_internal.h"
#include "drivers/cell_monitor/ams_spi6_board.h"
#include "drivers/cell_monitor/ams_spi_session.h"
#include <stdio.h>
#include <string.h>

static const char *cli_gpio_state_str(GPIO_PinState state)
{
    return (state == GPIO_PIN_SET) ? "HIGH" : "LOW";
}

static const char *cli_cs_active_str(GPIO_PinState state)
{
    return (state == GPIO_PIN_RESET) ? "ACTIVE" : "IDLE";
}

static bool cli_parse_cs_level(const char *arg, GPIO_PinState *state_out)
{
    if((arg == NULL) || (state_out == NULL))
    {
        return false;
    }

    if(!strcmp(arg, "low") || !strcmp(arg, "active") || !strcmp(arg, "assert"))
    {
        *state_out = GPIO_PIN_RESET;
        return true;
    }

    if(!strcmp(arg, "high") || !strcmp(arg, "idle") ||
       !strcmp(arg, "inactive") || !strcmp(arg, "deassert"))
    {
        *state_out = GPIO_PIN_SET;
        return true;
    }

    return false;
}

int cli_print_adbms_pin_report(const adbms6830_driver_t *smb)
{
    int ret = 0;
    GPIO_PinState cs_a_state = ams_spi6_chip_select_state(CS_A_GPIO_Port, CS_A_Pin);
    GPIO_PinState cs_b_state = ams_spi6_chip_select_state(CS_B_GPIO_Port, CS_B_Pin);

    ret |= cli_printline(cli, "ADBMS6822/6830 bench pin map from Cube/MCU breakout:");
    ret |= cli_printline(cli, "SPI6 SCK:PG13 MOSI:PG14 MISO:PG12 mode3 CPOL_HIGH CPHA_2EDGE");
    ret |= cli_printline(cli, "CS_A:PE2 active_low, CS_B:PE4 active_low");

    snprintf(outline, CLI_LINESZ,
             "firmware CS_A port:PE pin:2 state:%s %s",
             cli_gpio_state_str(cs_a_state),
             cli_cs_active_str(cs_a_state));
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "firmware CS_B port:PE pin:4 state:%s %s",
             cli_gpio_state_str(cs_b_state),
             cli_cs_active_str(cs_b_state));
    ret |= cli_printline(cli, outline);

    const cell_board_t *const board = cell_board_of(smb);
    if(board != NULL)
    {
        snprintf(outline, CLI_LINESZ,
                 "driver cs pointers present A:%d B:%d pins A:0x%04X B:0x%04X",
                 board->end[STRING_A].cs_port != NULL,
                 board->end[STRING_B].cs_port != NULL,
                 (unsigned)board->end[STRING_A].cs_pin,
                 (unsigned)board->end[STRING_B].cs_pin);
        ret |= cli_printline(cli, outline);
    }

    ret |= cli_printline(cli, "bench: scope PE4 for CS_B; PF4 is a stale/conflicting schematic note");
    return ret;
}

/* Immutable topology and HAL setup: no ADBMS owner mutex or bus access.
 * Keep UART output short so the report cannot starve the acquisition task. */
int cli_print_onboard_6822(const adbms6830_driver_t *smb)
{
    int ret = 0;
    const SPI_HandleTypeDef *hspi = cell_board_spi(smb);
    ret |= cli_printline(cli, "ONBOARD U1 schematic only (hardware not detected)");
    ret |= cli_printline(cli, "SPI6 PG13:SCK PG14:MOSI PG12:MISO; PHAPOL high => mode3");
    snprintf(outline, CLI_LINESZ, "Build SMBs:%u physical:%u APM:%u path:%s",
             (unsigned)NSMBS, (unsigned)ACCUMULATOR_PHYSICAL_CHAIN_COUNT,
             (unsigned)AMS_ENABLE_APM_2950,
             (ACCUMULATOR_SMB_STRING == STRING_A) ? "A/J1 PE2" : "B/J2 PE4");
    ret |= cli_printline(cli, outline);
    if(hspi != NULL)
    {
        snprintf(outline, CLI_LINESZ, "Live HAL mode3:%s prescaler_raw:0x%lX",
                 (hspi->Init.CLKPolarity == SPI_POLARITY_HIGH &&
                  hspi->Init.CLKPhase == SPI_PHASE_2EDGE) ? "YES" : "NO",
                 (unsigned long)hspi->Init.BaudRatePrescaler);
        ret |= cli_printline(cli, outline);
    }
    return ret;
}

static int cli_spi_pin_failure(ams_spi_status_t status)
{
    if(status == AMS_SPI_QUARANTINED)
        return cli_result(CLI_RESULT_HW_ERROR, "SPI6 quarantined; CS assertion refused");
    if(status == AMS_SPI_INVALID)
        return cli_result(CLI_RESULT_UNAVAILABLE, "CS target unavailable");
    return cli_result(cli_hardware_outcome(ams_spi6_to_hal(status)), "CS operation failed");
}

static int cli_set_one_cs(adbms6830_driver_t *smb, adbms_string string, GPIO_PinState state)
{
    const cell_board_t *const board = cell_board_of(smb);
    if(board == NULL || string > STRING_B) return cli_spi_pin_failure(AMS_SPI_INVALID);
    ams_spi_status_t status = ams_spi6_chip_select(board->end[string].handle, board->end[string].cs_port,
                                                  board->end[string].cs_pin, state);
    if(status != AMS_SPI_OK) return cli_spi_pin_failure(status);

    snprintf(outline, CLI_LINESZ,
             "%s set %s (%s)",
             cli_adbms_string_str(string),
             cli_gpio_state_str(state),
             cli_cs_active_str(state));
    return cli_printline(cli, outline);
}

static int cli_pulse_one_cs(adbms6830_driver_t *smb, adbms_string string, uint16_t count)
{
    const cell_board_t *const board = cell_board_of(smb);
    if(board == NULL || string > STRING_B) return cli_spi_pin_failure(AMS_SPI_INVALID);
    SPI_HandleTypeDef *const spi = board->end[string].handle;
    GPIO_TypeDef *port = board->end[string].cs_port;
    uint16_t pin = board->end[string].cs_pin;
    for(uint16_t i = 0u; i < count; i++)
    {
        ams_spi_status_t status = ams_spi6_chip_select(spi, port, pin, GPIO_PIN_RESET);
        if(status != AMS_SPI_OK) return cli_spi_pin_failure(status);

        cell_result_t low_delay = adbms6830_us_delay(smb, 100u);
        status = ams_spi6_chip_select(spi, port, pin, GPIO_PIN_SET);
        if(status != AMS_SPI_OK) return cli_spi_pin_failure(status);
        if(low_delay != CELL_OK) return cli_spi_pin_failure(ams_spi6_from_hal(cli_from_cell(low_delay)));
        cell_result_t high_delay = adbms6830_us_delay(smb, 100u);
        if(high_delay != CELL_OK) return cli_spi_pin_failure(ams_spi6_from_hal(cli_from_cell(high_delay)));
    }

    snprintf(outline, CLI_LINESZ,
             "%s pulsed active-low %u time(s), left IDLE/HIGH",
             cli_adbms_string_str(string), (unsigned)count);
    return cli_printline(cli, outline);
}

static ams_spi_status_t cli_pulse_candidate_pin(SPI_HandleTypeDef *handle, bool alternate,
                                                uint16_t count)
{
    for(uint16_t i = 0u; i < count; i++)
    {
        ams_spi_status_t status = ams_spi6_candidate_pin(handle, alternate, true);
        if(status != AMS_SPI_OK) return status;
        osDelay(1u);
        status = ams_spi6_candidate_pin(handle, alternate, false);
        if(status != AMS_SPI_OK) return status;
        osDelay(1u);
    }
    return AMS_SPI_OK;
}

int cli_handle_spi_candidate_pins(int argc, char *argv[], SPI_HandleTypeDef *handle)
{
    int ret = 0;
    const char *mode = argc >= 3 ? argv[2] : "alt";
    uint16_t count = 10u;
    if(argc >= 4 && !cli_parse_scope_repeat(argv[3], &count))
        return cli_result(CLI_RESULT_BAD_ARGS, "ERROR: count must be 1-100");
    if(strcmp(mode, "alt") && strcmp(mode, "both") && strcmp(mode, "pe4") && strcmp(mode, "pf4"))
        return cli_result(CLI_RESULT_BAD_ARGS, "Usage: spi cspins [alt|both|pe4|pf4] [count 1-100]");

    ams_spi_status_t status = ams_spi6_candidate_pins_enter(handle);
    if(status != AMS_SPI_OK) return cli_spi_pin_failure(status);

    ret |= cli_printline(cli, "CS candidate pin test: active-low pulses, both pins left HIGH/IDLE");
    ret |= cli_printline(cli, "Probe PE4 and PF4. This does not change runtime CS_B mapping.");
    if(!strcmp(mode, "pe4"))
    {
        ret |= cli_printline(cli, "pulsing PE4 only");
        status = cli_pulse_candidate_pin(handle, false, count);
    }
    else if(!strcmp(mode, "pf4"))
    {
        ret |= cli_printline(cli, "pulsing PF4 only");
        status = cli_pulse_candidate_pin(handle, true, count);
    }
    else if(!strcmp(mode, "both"))
    {
        ret |= cli_printline(cli, "pulsing PE4 block, then PF4 block");
        status = cli_pulse_candidate_pin(handle, false, count);
        if(status == AMS_SPI_OK)
        {
            osDelay(5u);
            status = cli_pulse_candidate_pin(handle, true, count);
        }
    }
    else
    {
        ret |= cli_printline(cli, "alternating PE4 then PF4");
        for(uint16_t i = 0u; i < count && status == AMS_SPI_OK; i++)
        {
            status = cli_pulse_candidate_pin(handle, false, 1u);
            if(status == AMS_SPI_OK) status = cli_pulse_candidate_pin(handle, true, 1u);
        }
    }
    ams_spi6_candidate_pins_leave(handle);
    if(status != AMS_SPI_OK) return cli_spi_pin_failure(status);

    snprintf(outline, CLI_LINESZ, "cspins mode:%s count:%u done; PE4/PF4 left idle high",
             mode, (unsigned)count);
    ret |= cli_printline(cli, outline);
    return ret;
}

int cli_handle_spi_cs(int argc, char *argv[], adbms6830_driver_t *smb)
{
    int ret = 0;
    adbms_string string;
    GPIO_PinState state;
    uint16_t count = 1u;

    if((argc < 3) || (argv[2] == NULL) || !strcmp(argv[2], "status"))
    {
        return cli_print_adbms_pin_report(smb);
    }

    if((argc >= 4) && (!strcmp(argv[2], "all") || !strcmp(argv[2], "both")))
    {
        if(!cli_parse_cs_level(argv[3], &state))
        {
            ret |= cli_printline(cli, "Usage: spi cs [a|b|all] [low|high|pulse] [count 1-100]");
            return ret;
        }

        int first = cli_set_one_cs(smb, STRING_A, state);
        int second = cli_set_one_cs(smb, STRING_B, state);
        return first != HAL_OK ? first : second;
    }

    if(!cli_parse_adbms_string(argv[2], &string) || (argc < 4) || (argv[3] == NULL))
    {
        ret |= cli_printline(cli, "Usage: spi cs [a|b|all] [low|high|pulse] [count 1-100]");
        return ret;
    }

    if(!strcmp(argv[3], "pulse"))
    {
        if(argc >= 5)
        {
            if(!cli_parse_scope_repeat(argv[4], &count))
            {
                ret |= cli_printline(cli, "ERROR: count must be 1-100");
                return ret;
            }
        }
        ret = cli_pulse_one_cs(smb, string, count);
        return ret == HAL_OK ? cli_print_adbms_pin_report(smb) : ret;
    }

    if(!cli_parse_cs_level(argv[3], &state))
    {
        ret |= cli_printline(cli, "Usage: spi cs [a|b|all] [low|high|pulse] [count 1-100]");
        return ret;
    }

    ret = cli_set_one_cs(smb, string, state);
    return ret == HAL_OK ? cli_print_adbms_pin_report(smb) : ret;
}
