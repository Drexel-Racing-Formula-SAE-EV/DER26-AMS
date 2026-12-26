/*
 * adbms6830.c
 *
 *  Created on: May 13, 2025
 *      Author: Mahad Faisal* (current implementation, 2026)
 *      First version by: Brendan Hoag
 */

#include <math.h>
#include <stddef.h>
#include <string.h>
#include "cmsis_os2.h"

#include "drivers/cell_monitor/adbms6830_functions.h"
#include "config/ams_build_profile.h"
#include "drivers/cell_monitor/ams_spi6_board.h"
#include "drivers/cell_monitor/adbms6830_internal.h"

/* configuration registers commands */
uint8_t adbms6830_WRCFGA[2]        = { 0x00, 0x01 };
uint8_t adbms6830_WRCFGB[2]        = { 0x00, 0x24 };
uint8_t adbms6830_RDCFGA[2]        = { 0x00, 0x02 };
uint8_t adbms6830_RDCFGB[2]        = { 0x00, 0x26 };

/* Pwm registers commands */
uint8_t adbms6830_WRPWM1[2]        = { 0x00, 0x20 };
uint8_t adbms6830_RDPWM1[2]        = { 0x00, 0x22 };

uint8_t adbms6830_WRPWM2[2]        = { 0x00, 0x21 };
uint8_t adbms6830_RDPWM2[2]        = { 0x00, 0x23 };

/* Mute and Unmute commands */
uint8_t adbms6830_MUTE[2]          = { 0x00, 0x28 };
uint8_t adbms6830_UNMUTE[2]        = { 0x00, 0x29 };
uint8_t adbms6830_SRST[2]          = { 0x00, 0x27 };
static void adbms6830_pack_pwma(adbms6830_driver_t *dev);
static void adbms6830_pack_pwmb(adbms6830_driver_t *dev);

/* Table 55 / Table 102: SNAP_ST and MUTE_ST report command state,
 * not writable configuration. Their physical state is checked separately. */
static uint8_t adbms6830_cfga_config_byte(uint8_t byte, uint8_t value)
{
    return (byte == 5u) ? (uint8_t)(value & (uint8_t)~0x30u) : value;
}

static bool adbms6830_cfga_config_matches(const uint8_t *expected,
                                         const uint8_t *actual)
{
    for(uint8_t byte = 0u; byte < TX_DATA; byte++)
    {
        if(adbms6830_cfga_config_byte(byte, expected[byte]) !=
           adbms6830_cfga_config_byte(byte, actual[byte]))
        {
            return false;
        }
    }
    return true;
}

cell_result_t adbms6830_verify_config_readback(adbms6830_driver_t *dev)
{
    cell_result_t first_error = CELL_OK;
    cell_result_t status;
    bool cfga_verified = false;
    bool cfgb_verified = false;
    bool session_owned = false;
    uint16_t expected_mask;

    if(!adbms6830_topology_valid(dev))
    {
        return CELL_ERROR;
    }

    expected_mask = adbms6830_expected_ic_mask(dev);
    adbms6830_increment_u32_sat(&dev->health.config_readback_count);
    dev->health.configa_mismatch_mask = 0u;
    dev->health.configb_mismatch_mask = 0u;
    dev->health.config_mismatch_mask = 0u;

    adbms6830_pack_cfga(dev);
    adbms6830_pack_cfgb(dev);

    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_CONFIG_CHECK;
    }

    status = adbms6830_read_session_begin(dev, &session_owned);
    if(status != CELL_OK)
    {
        dev->health.configa_mismatch_mask = expected_mask;
        dev->health.configb_mismatch_mask = expected_mask;
        dev->health.config_mismatch_mask = expected_mask;
        adbms6830_diag_note_status(dev, ADBMS6830_SPI_OP_CONFIG_CHECK, status);
        return status;
    }

    status = adbms6830_rd48_checked(dev, adbms6830_RDCFGA, shared_buf);
    if((status == CELL_OK) && adbms6830_last_read_integrity_ok(dev))
    {
        adbms6830_parse_cfga(dev, shared_buf);
        cfga_verified = true;
    }
    else
    {
        first_error = (status == CELL_OK) ? CELL_ERROR : status;
        dev->health.configa_mismatch_mask = expected_mask;
    }

    status = adbms6830_rd48_checked(dev, adbms6830_RDCFGB, shared_buf);
    if((status == CELL_OK) && adbms6830_last_read_integrity_ok(dev))
    {
        adbms6830_parse_cfgb(dev, shared_buf);
        cfgb_verified = true;
    }
    else if(first_error == CELL_OK)
    {
        first_error = (status == CELL_OK) ? CELL_ERROR : status;
    }
    if(!cfgb_verified)
    {
        dev->health.configb_mismatch_mask = expected_mask;
    }

    for(uint8_t ic = 0u; (ic < (uint8_t)dev->num_ics) && (ic < ADBMS6830_MAX_TRACKED_ICS); ic++)
    {
        uint16_t bit = (uint16_t)(1u << ic);
        bool mismatch = false;
        bool actual_cfg_mismatch = false;

        if(!cfga_verified ||
           !adbms6830_cfga_config_matches(dev->ics[ic].configa.tx_data,
                                         dev->ics[ic].configa.rx_data))
        {
            dev->health.configa_mismatch_mask |= bit;
            mismatch = true;
            actual_cfg_mismatch = true;
        }
        if(!cfgb_verified ||
           (memcmp(dev->ics[ic].configb.tx_data,
                   dev->ics[ic].configb.rx_data,
                   TX_DATA) != 0))
        {
            dev->health.configb_mismatch_mask |= bit;
            mismatch = true;
            actual_cfg_mismatch = true;
        }
        else
        {
            /* A rejected unauthorized timer payload remains safety-visible
             * until a later transport-clean read proves the device still
             * contains the reviewed safe image. */
            dev->health.config_write_guard_fault_mask &= (uint16_t)~bit;
        }
        if((dev->health.config_write_guard_fault_mask & bit) != 0u)
        {
            dev->health.configb_mismatch_mask |= bit;
            mismatch = true;
        }
        if(mismatch)
        {
            dev->health.config_mismatch_mask |= bit;
            if(actual_cfg_mismatch)
            {
                adbms6830_increment_u32_sat(&dev->health.config_mismatch_count[ic]);
            }
        }
    }

    if((first_error == CELL_OK) && (dev->health.config_mismatch_mask != 0u))
    {
        first_error = CELL_ERROR;
    }

    adbms6830_read_session_end(dev, session_owned);
    adbms6830_diag_note_status(dev, ADBMS6830_SPI_OP_CONFIG_CHECK, first_error);
    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_CONFIG_CHECK;
        dev->spi_debug.last_status = first_error;
    }

    return first_error;
}

uint16_t adbms6830_confirm_resets(adbms6830_driver_t *dev)
{
    if(!adbms6830_topology_valid(dev))
    {
        return 0u;
    }

    adbms_spi_lock();
    const uint16_t suspects = dev->health.suspect_reset_mask;
    uint16_t answered[2] = {0u, 0u};
    uint16_t reset = 0u;
    bool session_owned = false;

    adbms6830_pack_cfga(dev);
    adbms6830_pack_cfgb(dev);
    if(adbms6830_read_session_begin(dev, &session_owned) == CELL_OK)
    {
        /* Two tries each: the first may still show the wrong counter. */
        for(uint8_t read = 0u; read < 4u; read++)
        {
            const uint8_t group = read & 1u;
            if(((suspects & (uint16_t)~answered[group]) == 0u) ||
               (adbms6830_rd48_checked(dev, (group == 0u) ? adbms6830_RDCFGA :
                                       adbms6830_RDCFGB, shared_buf) != CELL_OK))
            {
                continue;
            }
            const uint16_t before = answered[group];
            for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
            {
                const uint16_t bit = (uint16_t)(1u << ic);
                const uint8_t *const rx = &shared_buf[(uint16_t)ic * RX_DATA];
                if(((suspects & bit & (uint16_t)~answered[group]) == 0u) ||
                   !adbms6830_read_packet_pec_ok(rx))
                {
                    continue;
                }
                answered[group] |= bit;
                /* Never 0 in our settings: REFON, and the OV and UV limits. */
                if((group == 0u) ?
                   (((dev->ics[ic].configa.tx_data[0] & 0x80u) != 0u) && ((rx[0] & 0x80u) == 0u)) :
                   ((rx[0] | rx[1] | rx[2]) == 0u))
                {
                    reset |= bit;
                }
            }
            if(answered[group] == before)
            {
                break;  /* dead link: do not hold up the scan */
            }
        }
    }
    adbms6830_read_session_end(dev, session_owned);

    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        const uint16_t bit = (uint16_t)(1u << ic);
        if((reset & bit) != 0u)
        {
            dev->health.unexpected_counter_reset_mask |= bit;
            dev->health.sticky_unexpected_counter_reset_mask |= bit;
            adbms6830_increment_u32_sat(&dev->health.unexpected_counter_reset_count[ic]);
        }
    }
    dev->health.suspect_reset_mask = (uint16_t)(suspects &
        (uint16_t)~(reset | (answered[0] & answered[1])));
    adbms_spi_unlock();
    return reset;
}

cell_result_t adbms6830_verify_balance_readback(adbms6830_driver_t *dev)
{
    cell_result_t first_error = CELL_OK;
    cell_result_t status;
    uint16_t expected_mask;
    bool session_owned = false;

    if(!adbms6830_topology_valid(dev))
    {
        return CELL_ERROR;
    }

    expected_mask = adbms6830_expected_ic_mask(dev);
    adbms6830_increment_u32_sat(&dev->health.balance_readback_count);
    dev->health.balance_cfgb_mismatch_mask = 0u;
    dev->health.balance_pwma_mismatch_mask = 0u;
    dev->health.balance_pwmb_mismatch_mask = 0u;
    dev->health.balance_mismatch_mask = 0u;

    adbms6830_pack_cfgb(dev);
    adbms6830_pack_pwma(dev);
    adbms6830_pack_pwmb(dev);

    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_BALANCE_CHECK;
    }

    /* RDCFGB/RDPWMA/RDPWMB are one logical verification epoch.  Establish
     * chain readiness once and keep these back-to-back reads in the same
     * short awake session rather than paying a full six-device wake before
     * every register group.  No long conversion wait occurs in this epoch. */
    status = adbms6830_read_session_begin(dev, &session_owned);
    if(status != CELL_OK)
    {
        dev->health.balance_cfgb_mismatch_mask = expected_mask;
        dev->health.balance_pwma_mismatch_mask = expected_mask;
        dev->health.balance_pwmb_mismatch_mask = expected_mask;
        dev->health.balance_mismatch_mask = expected_mask;
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            adbms6830_increment_u32_sat(&dev->health.balance_mismatch_count[ic]);
        }
        first_error = status;
        adbms6830_diag_note_status(dev, ADBMS6830_SPI_OP_BALANCE_CHECK, first_error);
        if(dev->spi_debug.enabled)
        {
            dev->spi_debug.last_status = first_error;
        }
        return first_error;
    }

    status = adbms6830_rd48_checked(dev, adbms6830_RDCFGB, shared_buf);
    if((status == CELL_OK) && adbms6830_last_read_integrity_ok(dev))
    {
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            if(memcmp(dev->ics[ic].configb.tx_data,
                      &shared_buf[(uint16_t)ic * RX_DATA],
                      TX_DATA) != 0)
            {
                dev->health.balance_cfgb_mismatch_mask |= (uint16_t)(1u << ic);
            }
        }
    }
    else
    {
        dev->health.balance_cfgb_mismatch_mask = expected_mask;
        first_error = (status == CELL_OK) ? CELL_ERROR : status;
    }

    status = adbms6830_rd48_checked(dev, adbms6830_RDPWM1, shared_buf);
    if((status == CELL_OK) && adbms6830_last_read_integrity_ok(dev))
    {
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            if(memcmp(dev->ics[ic].pwma.tx_data,
                      &shared_buf[(uint16_t)ic * RX_DATA],
                      TX_DATA) != 0)
            {
                dev->health.balance_pwma_mismatch_mask |= (uint16_t)(1u << ic);
            }
        }
    }
    else
    {
        dev->health.balance_pwma_mismatch_mask = expected_mask;
        if(first_error == CELL_OK)
        {
            first_error = (status == CELL_OK) ? CELL_ERROR : status;
        }
    }

    status = adbms6830_rd48_checked(dev, adbms6830_RDPWM2, shared_buf);
    if((status == CELL_OK) && adbms6830_last_read_integrity_ok(dev))
    {
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            if(memcmp(dev->ics[ic].pwmb.tx_data,
                      &shared_buf[(uint16_t)ic * RX_DATA],
                      TX_DATA) != 0)
            {
                dev->health.balance_pwmb_mismatch_mask |= (uint16_t)(1u << ic);
            }
        }
    }
    else
    {
        dev->health.balance_pwmb_mismatch_mask = expected_mask;
        if(first_error == CELL_OK)
        {
            first_error = (status == CELL_OK) ? CELL_ERROR : status;
        }
    }

    dev->health.balance_mismatch_mask =
        (uint16_t)(dev->health.balance_cfgb_mismatch_mask |
                   dev->health.balance_pwma_mismatch_mask |
                   dev->health.balance_pwmb_mismatch_mask);

    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        if((dev->health.balance_mismatch_mask & (uint16_t)(1u << ic)) != 0u)
        {
            adbms6830_increment_u32_sat(&dev->health.balance_mismatch_count[ic]);
        }
    }

    if((first_error == CELL_OK) && (dev->health.balance_mismatch_mask != 0u))
    {
        first_error = CELL_ERROR;
    }

    adbms6830_read_session_end(dev, session_owned);
    adbms6830_diag_note_status(dev, ADBMS6830_SPI_OP_BALANCE_CHECK, first_error);
    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_BALANCE_CHECK;
        dev->spi_debug.last_status = first_error;
    }

    return first_error;
}

cell_result_t adBms6830_init(adbms6830_driver_t* dev,
						   uint8_t num_ics,
						   uint8_t physical_chain_count,
						   adbms6830_asic* ics,
					   uint8_t ics_capacity,
					   SPI_HandleTypeDef* hspi,
					   GPIO_TypeDef* cs_port_a,
					   GPIO_TypeDef* cs_port_b,
					   uint16_t cs_pin_a,
					   uint16_t cs_pin_b,
                           adbms_string selected_string,
					   TIM_HandleTypeDef *htim)
{
	cell_result_t status;

	if(dev == NULL)
	{
		return CELL_ERROR;
	}

	memset(dev, 0, sizeof(*dev));
	dev->ics = ics;
	dev->ics_capacity = ics_capacity;
	dev->hspi = hspi;
	dev->cs_port[0] = cs_port_a;
	dev->cs_port[1] = cs_port_b;
	dev->cs_pin[0] = cs_pin_a;
	dev->cs_pin[1] = cs_pin_b;
	dev->htim = htim;
	dev->delay_last_status = (htim != NULL) ? CELL_OK : CELL_ERROR;
	dev->spi_debug.enabled = true;
	dev->spi_debug.last_status = CELL_ERROR;
	dev->spi_debug.last_tx_status = CELL_ERROR;
	dev->spi_debug.last_rx_status = CELL_ERROR;
	dev->spi_debug.last_xfer_status = CELL_ERROR;
	dev->health.last_status = CELL_ERROR;

	if((num_ics == 0u) ||
	   (num_ics > ADBMS6830_MAX_TRACKED_ICS) ||
	   (physical_chain_count < num_ics) ||
	   (physical_chain_count > ADBMS6830_MAX_PHYSICAL_DEVICES) ||
	   (ics == NULL) ||
	   (ics_capacity < num_ics) ||
	   (hspi == NULL) ||
	   (cs_port_a == NULL) ||
	   (cs_port_b == NULL) ||
	   (cs_pin_a == 0u) ||
	   (cs_pin_b == 0u) ||
       ((selected_string != STRING_A) && (selected_string != STRING_B)))
	{
		return CELL_ERROR;
	}

	memset(ics, 0, sizeof(*ics) * num_ics);
	dev->num_ics = num_ics;
	dev->physical_chain_count = physical_chain_count;

	memset(&dev->spi_debug, 0, sizeof(dev->spi_debug));
	dev->spi_debug.enabled = true;
	dev->spi_debug.last_status = CELL_OK;
	dev->spi_debug.last_tx_status = CELL_OK;
	dev->spi_debug.last_rx_status = CELL_OK;
	dev->spi_debug.last_xfer_status = CELL_OK;
	memset(&dev->health, 0, sizeof(dev->health));
	dev->health.last_status = CELL_OK;
	adbms6830_note_counter_reset(dev);

	for(uint8_t ic = 0u; ic < ADBMS6830_MAX_TRACKED_ICS; ic++)
	{
		dev->last_cell_updated_mask[ic] = 0u;
		dev->last_cell_pec_mask[ic] = 0u;
		dev->last_scell_updated_mask[ic] = 0u;
		dev->last_scell_pec_mask[ic] = 0u;
		dev->last_temp_updated_mask[ic] = 0u;
		for(uint8_t mux = 0u; mux < ADBMS6830_MUX_COUNT; mux++)
		{
			dev->mux_selected_channel[ic][mux] = UINT8_MAX;
		}
	}
	memset(dev->mux_selection_valid_mask, 0, sizeof(dev->mux_selection_valid_mask));
	memset(dev->diag, 0, sizeof(dev->diag));

	/* Deassert both host chip-selects before selecting the commanded access
	 * direction.  The one-SMB EVAL path enters from String B, while the final
	 * five-SMB + ADBMS2950 ring addresses the SMB subset from String A and the
	 * APM from String B.  Do not bury that board-topology choice in the driver. */
	dev->string = STRING_B;
	adbms6830_set_cs(dev, 1);
	dev->string = STRING_A;
	adbms6830_set_cs(dev, 1);
	dev->string = selected_string;
	dev->write_string = selected_string;

	status = adbms6830_wakeup_checked(dev);
	if(status == CELL_OK)
	{
		status = adbms6830_cmd_checked(dev, adbms6830_SRST);
	}
	if(status != CELL_OK)
	{
		adbms6830_diag_note_status(dev, ADBMS6830_SPI_OP_CMD, status);
		return status;
	}
	status = adbms6830_us_delay(dev, 300u);
	if(status != CELL_OK)
	{
		adbms6830_diag_note_status(dev, ADBMS6830_SPI_OP_CMD, status);
		return status;
	}

	/* Identify the complete leading String-A subset before writing any
	 * configuration.  The ADBMS2950 also returns a valid RDSID packet, so PEC
	 * alone cannot detect a swapped physical order. */
	status = adbms6830_read_sid(dev);
	if(status != CELL_OK)
	{
		adbms6830_diag_note_status(dev, ADBMS6830_SPI_OP_READ_SID, status);
		return status;
	}

	adbms6830_reset_cfg(dev);

	status = adbms6830_wrcfga_checked(dev);
	if(status != CELL_OK)
	{
		adbms6830_diag_note_status(dev, ADBMS6830_SPI_OP_WR48, status);
		return status;
	}
    status = adbms6830_wrcfgb_checked_reason(
        dev, ADBMS6830_CFGB_WRITE_INITIALIZATION);
	if(status != CELL_OK)
	{
		adbms6830_diag_note_status(dev, ADBMS6830_SPI_OP_WR48, status);
		return status;
	}

	return CELL_OK;
}

void adbms6830_reset_cfg(adbms6830_driver_t *dev)
{
	uint16_t vov_value;
	uint16_t vuv_value;
	uint8_t rbits = 12;

	if(!adbms6830_topology_valid(dev))
	{
		return;
	}

	/* ADC Command Configuration */
	dev->adc_config.REDUNDANT_MEASUREMENT = RD_OFF;
	dev->adc_config.AUX_CH_TO_CONVERT = AUX_ALL;
	dev->adc_config.CONTINUOUS_MEASUREMENT = SINGLE;
	dev->adc_config.CELL_OPEN_WIRE_DETECTION = OW_OFF_ALL_CH;
	dev->adc_config.AUX_OPEN_WIRE_DETECTION = AUX_OW_OFF;
	dev->adc_config.OPEN_WIRE_CURRENT_SOURCE = PUP_DOWN;
	dev->adc_config.DISCHARGE_PERMITTED = DCP_OFF;
	dev->adc_config.RESET_FILTER = RSTF_OFF;
	dev->adc_config.INJECT_ERR_SPI_READ = WITHOUT_ERR;

	/* Set Over & Under Voltage conditions */
	dev->thresholds.OV_THRESHOLD = 4.2;
	dev->thresholds.UV_THRESHOLD = 3.0;
	dev->thresholds.OWC_Threshold = 2000;
	dev->thresholds.OWA_Threshold = 50000;

	/* Loop measurement setup */
	dev->loop_manager.LOOP_MEASUREMENT_COUNT = 1;
	dev->loop_manager.MEASUREMENT_LOOP_TIME = 10;
	dev->loop_manager.loop_count = 0;
	dev->loop_manager.pladc_count = 0;
	dev->loop_manager.MEASURE_CELL = ENABLED;
	dev->loop_manager.MEASURE_AVG_CELL = ENABLED;
	dev->loop_manager.MEASURE_F_CELL = ENABLED;
	dev->loop_manager.MEASURE_S_VOLTAGE = ENABLED;
	dev->loop_manager.MEASURE_AUX = DISABLED;
	dev->loop_manager.MEASURE_RAUX = DISABLED;
	dev->loop_manager.MEASURE_STAT = DISABLED;

	for(uint8_t i = 0u; i < (uint8_t)dev->num_ics; i++)
	{
		float over_voltage = dev->thresholds.OV_THRESHOLD;
		float under_voltage = dev->thresholds.UV_THRESHOLD;
		/* Setup cell_asic */
		/* Init config A */
		dev->ics[i].tx_cfga.refon = PWR_UP;
		dev->ics[i].tx_cfga.cth   = 1u;      /* 001: 8.1 mV datasheet default */
        dev->ics[i].tx_cfga.flag_d = 0u;
        dev->ics[i].tx_cfga.fc = (uint8_t)(AMS_ADBMS_IIR_FC & 0x07u);
		dev->ics[i].tx_cfga.gpo   = 0x3FFu;

		/* Init config B */
		over_voltage = (over_voltage - 1.5);
		over_voltage = over_voltage / (16 * 0.000150);
		vov_value = (uint16_t )(over_voltage + 2 * (1 << (rbits - 1)));
		vov_value &= 0xFFF;
		dev->ics[i].tx_cfgb.vov = vov_value;

		under_voltage = (under_voltage - 1.5);
		under_voltage = under_voltage / (16 * 0.000150);
		vuv_value = (uint16_t )(under_voltage + 2 * (1 << (rbits - 1)));
		vuv_value &= 0xFFF;
		dev->ics[i].tx_cfgb.vuv = vuv_value;
		dev->ics[i].tx_cfgb.dtmen = 0u;
		dev->ics[i].tx_cfgb.dtrng = 0u;
		dev->ics[i].tx_cfgb.dcto  = 0u;
		dev->ics[i].tx_cfgb.dcc   = 0u;
		memset(dev->ics[i].PwmA.pwma, 0, sizeof(dev->ics[i].PwmA.pwma));
		memset(dev->ics[i].PwmB.pwmb, 0, sizeof(dev->ics[i].PwmB.pwmb));
		memset(dev->ics[i].pwma.tx_data, 0, sizeof(dev->ics[i].pwma.tx_data));
		memset(dev->ics[i].pwmb.tx_data, 0, sizeof(dev->ics[i].pwmb.tx_data));
	}
    dev->filtered_voltage_ready = false;
    dev->filtered_successful_epoch_count = 0u;
    dev->filter_ready_after_ms = 60u; /* 21 Hz: ~52 ms to 0.1%; keep explicit margin. */
}

void adbms6830_wrcfga(adbms6830_driver_t *dev)
{
	(void)adbms6830_wrcfga_checked(dev);
}

cell_result_t adbms6830_wrcfga_checked(adbms6830_driver_t *dev)
{
	if(!adbms6830_topology_valid(dev))
	{
		return CELL_ERROR;
	}

	adbms6830_asic *ic = dev->ics;
	adbms6830_pack_cfga(dev);
    for (uint8_t cic = 0; cic < dev->num_ics; cic++)
    {
      for (uint8_t data = 0; data < TX_DATA; data++)
      {
        shared_buf[(cic * TX_DATA) + data] = ic[cic].configa.tx_data[data];
      }
    }
	return adbms6830_wr48_checked(dev, adbms6830_WRCFGA, shared_buf);
}

const char *adbms6830_cfgb_write_reason_str(adbms6830_cfgb_write_reason_t reason)
{
    switch(reason)
    {
    case ADBMS6830_CFGB_WRITE_UNSPECIFIED: return "unspecified";
    case ADBMS6830_CFGB_WRITE_INITIALIZATION: return "initialization";
    case ADBMS6830_CFGB_WRITE_BALANCE_APPLY: return "balance_apply";
    case ADBMS6830_CFGB_WRITE_BALANCE_CLEAR: return "balance_clear";
    case ADBMS6830_CFGB_WRITE_BALANCE_RECOVERY: return "balance_recovery";
    case ADBMS6830_CFGB_WRITE_CONFIG_STRESS: return "config_stress";
    case ADBMS6830_CFGB_WRITE_DISCHARGE_TIMER_CONFIG: return "timer_config";
    case ADBMS6830_CFGB_WRITE_BENCH_TIMER_REFRESH: return "bench_timer_refresh";
    default: return "unknown";
    }
}

static bool adbms6830_cfgb_timer_write_allowed(
    adbms6830_cfgb_write_reason_t reason)
{
#if AMS_ENABLE_ADBMS_DISCHARGE_TIMER
    return reason == ADBMS6830_CFGB_WRITE_DISCHARGE_TIMER_CONFIG;
#else
    (void)reason;
    return false;
#endif
}

static bool adbms6830_cfgb_balance_shadow_active(const adbms6830_asic *ic)
{
    if(ic == NULL)
    {
        return false;
    }

    if(ic->tx_cfgb.dcc != 0u)
    {
        return true;
    }
    for(uint8_t cell = 0u; cell < PWMA; cell++)
    {
        if(ic->PwmA.pwma[cell] != 0u)
        {
            return true;
        }
    }
    for(uint8_t cell = 0u; cell < PWMB; cell++)
    {
        if(ic->PwmB.pwmb[cell] != 0u)
        {
            return true;
        }
    }
    return false;
}

static adbms6830_cfgb_write_event_t *adbms6830_cfgb_history_begin(
    adbms6830_driver_t *dev,
    adbms6830_cfgb_write_reason_t reason,
    const uint8_t *payload,
    uint16_t timer_nonzero_mask,
    uint16_t balance_shadow_mask,
    uint16_t rejected_mask)
{
    adbms6830_cfgb_write_event_t *event;
    uint8_t index;
    uint8_t ic_count;

    if((dev == NULL) || (payload == NULL))
    {
        return NULL;
    }

    index = dev->cfgb_write_history_index;
    if(index >= ADBMS6830_CFGB_WRITE_HISTORY_DEPTH)
    {
        index = 0u;
    }
    event = &dev->cfgb_write_history[index];
    memset(event, 0, sizeof(*event));

    adbms6830_increment_u32_sat(&dev->cfgb_write_total_count);
    event->sequence = dev->cfgb_write_total_count;
#if AMS_HOST_TEST
    event->tick_ms = dev->cfgb_write_total_count;
#else
    event->tick_ms = HAL_GetTick();
#endif
    event->reason = reason;
    /* CELL_BUSY means "attempt recorded, transfer result not committed yet".
     * The result is updated before the owner lock is released. */
    event->status = CELL_BUSY;
    event->string = dev->string;
    event->timer_nonzero_mask = timer_nonzero_mask;
    event->balance_shadow_mask = balance_shadow_mask;
    event->rejected_mask = rejected_mask;

    ic_count = (dev->num_ics > (int)ADBMS6830_MAX_TRACKED_ICS) ?
               ADBMS6830_MAX_TRACKED_ICS : (uint8_t)dev->num_ics;
    event->ic_count = ic_count;
    for(uint8_t ic = 0u; ic < ic_count; ic++)
    {
        memcpy(event->payload[ic], &payload[(uint16_t)ic * TX_DATA], TX_DATA);
    }

    dev->cfgb_write_history_index =
        (uint8_t)((index + 1u) % ADBMS6830_CFGB_WRITE_HISTORY_DEPTH);
    if(dev->cfgb_write_history_count < ADBMS6830_CFGB_WRITE_HISTORY_DEPTH)
    {
        dev->cfgb_write_history_count++;
    }
    return event;
}

void adbms6830_disable_discharge_timer_shadow(adbms6830_driver_t *dev)
{
    if(!adbms6830_topology_valid(dev))
    {
        return;
    }

    adbms_spi_lock();
    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        dev->ics[ic].tx_cfgb.dtmen = 0u;
        dev->ics[ic].tx_cfgb.dtrng = 0u;
        dev->ics[ic].tx_cfgb.dcto = 0u;
    }
    adbms6830_pack_cfgb(dev);
    adbms_spi_unlock();
}

void adbms6830_wrcfgb(adbms6830_driver_t *dev)
{
	(void)adbms6830_wrcfgb_checked(dev);
}

cell_result_t adbms6830_wrcfgb_checked(adbms6830_driver_t *dev)
{
	return adbms6830_wrcfgb_checked_reason(
		dev, ADBMS6830_CFGB_WRITE_UNSPECIFIED);
}

cell_result_t adbms6830_wrcfgb_checked_reason(
    adbms6830_driver_t *dev,
    adbms6830_cfgb_write_reason_t reason)
{
    uint8_t payload[ADBMS6830_MAX_TRACKED_ICS * TX_DATA] = {0u};
    uint16_t timer_nonzero_mask = 0u;
    uint16_t balance_shadow_mask = 0u;
    uint16_t rejected_mask = 0u;
    adbms6830_cfgb_write_event_t *history_event;
    cell_result_t status;

    if(!adbms6830_topology_valid(dev))
    {
        return CELL_ERROR;
    }

    /* The owner mutex is recursive.  Taking it here guarantees that the exact
     * payload validated below is the payload clocked onto the bus, even when a
     * caller already owns the larger logical transaction. */
    adbms_spi_lock();

    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        const cfb6830_ *cfg = &dev->ics[ic].tx_cfgb;
        uint8_t *dst = &payload[(uint16_t)ic * TX_DATA];
        uint16_t bit = (uint16_t)(1u << ic);

        dst[0] = (uint8_t)cfg->vuv;
        dst[1] = (uint8_t)(((cfg->vov & 0x000Fu) << 4u) |
                           (cfg->vuv >> 8u));
        dst[2] = (uint8_t)((cfg->vov >> 4u) & 0x00FFu);
        dst[3] = (uint8_t)(((cfg->dtmen & 0x01u) << 7u) |
                           ((cfg->dtrng & 0x01u) << 6u) |
                           (cfg->dcto & 0x3Fu));
        dst[4] = (uint8_t)(cfg->dcc & 0x00FFu);
        dst[5] = (uint8_t)(cfg->dcc >> 8u);
        memcpy(dev->ics[ic].configb.tx_data, dst, TX_DATA);

        if(dst[3] != 0u)
        {
            timer_nonzero_mask |= bit;
        }
        if(adbms6830_cfgb_balance_shadow_active(&dev->ics[ic]))
        {
            balance_shadow_mask |= bit;
        }
    }

    if((timer_nonzero_mask != 0u) &&
       !adbms6830_cfgb_timer_write_allowed(reason))
    {
        rejected_mask = timer_nonzero_mask;
        dev->health.config_write_guard_fault_mask |= rejected_mask;
        dev->health.sticky_config_write_guard_fault_mask |= rejected_mask;
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            uint16_t bit = (uint16_t)(1u << ic);
            if((rejected_mask & bit) != 0u)
            {
                adbms6830_increment_u32_sat(
                    &dev->health.config_write_guard_reject_count[ic]);
                /* Preserve the rejected bytes in history, then restore the
                 * software shadow to the reviewed timer-disabled policy. */
                dev->ics[ic].tx_cfgb.dtmen = 0u;
                dev->ics[ic].tx_cfgb.dtrng = 0u;
                dev->ics[ic].tx_cfgb.dcto = 0u;
            }
        }
        adbms6830_pack_cfgb(dev);
        status = CELL_ERROR;
        history_event = adbms6830_cfgb_history_begin(
            dev, reason, payload, timer_nonzero_mask,
            balance_shadow_mask, rejected_mask);
        if(history_event != NULL)
        {
            history_event->status = status;
        }
        adbms6830_diag_note_status(dev, ADBMS6830_SPI_OP_WR48, status);
        if(dev->spi_debug.enabled)
        {
            dev->spi_debug.last_op = ADBMS6830_SPI_OP_WR48;
            dev->spi_debug.last_status = status;
            adbms6830_increment_u32_sat(&dev->spi_debug.error_count);
        }
        adbms_spi_unlock();
        return status;
    }

    /* Commit the exact payload to history before the physical transfer. */
    history_event = adbms6830_cfgb_history_begin(
        dev, reason, payload, timer_nonzero_mask,
        balance_shadow_mask, rejected_mask);
    status = adbms6830_wr48_checked(dev, adbms6830_WRCFGB, payload);
    if(history_event != NULL)
    {
        history_event->status = status;
    }
    adbms_spi_unlock();
    return status;
}

static void adbms6830_pack_pwma(adbms6830_driver_t *dev)
{
	adbms6830_asic *ics = dev->ics;
	for(uint8_t curr_ic = 0; curr_ic < dev->num_ics; curr_ic++)
	{
		memset(ics[curr_ic].pwma.tx_data, 0, TX_DATA);
		ics[curr_ic].pwma.tx_data[0] = (uint8_t)(((ics[curr_ic].PwmA.pwma[1] & 0x0Fu) << 4) |
		                                         (ics[curr_ic].PwmA.pwma[0] & 0x0Fu));
		ics[curr_ic].pwma.tx_data[1] = (uint8_t)(((ics[curr_ic].PwmA.pwma[3] & 0x0Fu) << 4) |
		                                         (ics[curr_ic].PwmA.pwma[2] & 0x0Fu));
		ics[curr_ic].pwma.tx_data[2] = (uint8_t)(((ics[curr_ic].PwmA.pwma[5] & 0x0Fu) << 4) |
		                                         (ics[curr_ic].PwmA.pwma[4] & 0x0Fu));
		ics[curr_ic].pwma.tx_data[3] = (uint8_t)(((ics[curr_ic].PwmA.pwma[7] & 0x0Fu) << 4) |
		                                         (ics[curr_ic].PwmA.pwma[6] & 0x0Fu));
		ics[curr_ic].pwma.tx_data[4] = (uint8_t)(((ics[curr_ic].PwmA.pwma[9] & 0x0Fu) << 4) |
		                                         (ics[curr_ic].PwmA.pwma[8] & 0x0Fu));
		ics[curr_ic].pwma.tx_data[5] = (uint8_t)(((ics[curr_ic].PwmA.pwma[11] & 0x0Fu) << 4) |
		                                         (ics[curr_ic].PwmA.pwma[10] & 0x0Fu));
	}
}

static void adbms6830_pack_pwmb(adbms6830_driver_t *dev)
{
	adbms6830_asic *ics = dev->ics;
	for(uint8_t curr_ic = 0; curr_ic < dev->num_ics; curr_ic++)
	{
		/* Table 96: PSR2..PSR5 are fixed ones, not PWM channels. */
		memset(ics[curr_ic].pwmb.tx_data, 0xFF, TX_DATA);
		ics[curr_ic].pwmb.tx_data[0] = (uint8_t)(((ics[curr_ic].PwmB.pwmb[1] & 0x0Fu) << 4) |
		                                         (ics[curr_ic].PwmB.pwmb[0] & 0x0Fu));
		ics[curr_ic].pwmb.tx_data[1] = (uint8_t)(((ics[curr_ic].PwmB.pwmb[3] & 0x0Fu) << 4) |
		                                         (ics[curr_ic].PwmB.pwmb[2] & 0x0Fu));
	}
}

cell_result_t adbms6830_wrpwma_checked(adbms6830_driver_t *dev)
{
	if(!adbms6830_topology_valid(dev))
	{
		return CELL_ERROR;
	}

	adbms6830_pack_pwma(dev);
	for(uint8_t cic = 0; cic < dev->num_ics; cic++)
	{
		for(uint8_t data = 0; data < TX_DATA; data++)
		{
			shared_buf[(cic * TX_DATA) + data] = dev->ics[cic].pwma.tx_data[data];
		}
	}
	return adbms6830_wr48_checked(dev, adbms6830_WRPWM1, shared_buf);
}

cell_result_t adbms6830_wrpwmb_checked(adbms6830_driver_t *dev)
{
	if(!adbms6830_topology_valid(dev))
	{
		return CELL_ERROR;
	}

	adbms6830_pack_pwmb(dev);
	for(uint8_t cic = 0; cic < dev->num_ics; cic++)
	{
		for(uint8_t data = 0; data < TX_DATA; data++)
		{
			shared_buf[(cic * TX_DATA) + data] = dev->ics[cic].pwmb.tx_data[data];
		}
	}
	return adbms6830_wr48_checked(dev, adbms6830_WRPWM2, shared_buf);
}

cell_result_t adbms6830_write_pwm_checked(adbms6830_driver_t *dev)
{
	cell_result_t status = adbms6830_wrpwma_checked(dev);
	if(status != CELL_OK)
	{
		return status;
	}
	return adbms6830_wrpwmb_checked(dev);
}

void adbms6830_rdcfga(adbms6830_driver_t *dev)
{
	if((adbms6830_rd48_checked(dev, adbms6830_RDCFGA, shared_buf) == CELL_OK) &&
	   adbms6830_last_read_integrity_ok(dev))
	{
		adbms6830_parse_cfga(dev, shared_buf);
	}
}

void adbms6830_rdcfgb(adbms6830_driver_t *dev)
{
	if((adbms6830_rd48_checked(dev, adbms6830_RDCFGB, shared_buf) == CELL_OK) &&
	   adbms6830_last_read_integrity_ok(dev))
	{
		adbms6830_parse_cfgb(dev, shared_buf);
	}
}

void adbms6830_pack_cfga(adbms6830_driver_t *dev)
{
	if(!adbms6830_topology_valid(dev))
	{
		return;
	}

	adbms6830_asic *ics = dev->ics;
	for(uint8_t curr_ic = 0; curr_ic < dev->num_ics; curr_ic++)
	{
		ics[curr_ic].configa.tx_data[0] = (((ics[curr_ic].tx_cfga.refon & 0x01) << 7) | (ics[curr_ic].tx_cfga.cth & 0x07));
		ics[curr_ic].configa.tx_data[1] = (ics[curr_ic].tx_cfga.flag_d & 0xFF);
		ics[curr_ic].configa.tx_data[2] = (((ics[curr_ic].tx_cfga.soakon & 0x01) << 7) | ((ics[curr_ic].tx_cfga.owrng & 0x01) << 6) | ((ics[curr_ic].tx_cfga.owa & 0x07) << 3));
		ics[curr_ic].configa.tx_data[3] = ((ics[curr_ic].tx_cfga.gpo & 0x00FF));
		ics[curr_ic].configa.tx_data[4] = ((ics[curr_ic].tx_cfga.gpo & 0x0300)>>8);
		ics[curr_ic].configa.tx_data[5] = (((ics[curr_ic].tx_cfga.snap & 0x01) << 5) | ((ics[curr_ic].tx_cfga.mute_st & 0x01) << 4) | ((ics[curr_ic].tx_cfga.comm_bk & 0x01) << 3) | (ics[curr_ic].tx_cfga.fc & 0x07));
	}
}

void adbms6830_pack_cfgb(adbms6830_driver_t *dev)
{
	if(!adbms6830_topology_valid(dev))
	{
		return;
	}

	adbms6830_asic *ics = dev->ics;
	for(uint8_t curr_ic = 0; curr_ic < dev->num_ics; curr_ic++)
	{
		ics[curr_ic].configb.tx_data[0] = ((ics[curr_ic].tx_cfgb.vuv ));
		ics[curr_ic].configb.tx_data[1] = (((ics[curr_ic].tx_cfgb.vov & 0x000F) << 4) | ((ics[curr_ic].tx_cfgb.vuv ) >> 8));
		ics[curr_ic].configb.tx_data[2] = ((ics[curr_ic].tx_cfgb.vov >>4)&0x0FF);
		ics[curr_ic].configb.tx_data[3] = (((ics[curr_ic].tx_cfgb.dtmen & 0x01) << 7) | ((ics[curr_ic].tx_cfgb.dtrng & 0x01) << 6) | ((ics[curr_ic].tx_cfgb.dcto & 0x3F) << 0));
		ics[curr_ic].configb.tx_data[4] = ((ics[curr_ic].tx_cfgb.dcc & 0xFF));
		ics[curr_ic].configb.tx_data[5] = ((ics[curr_ic].tx_cfgb.dcc >>8 ));
	}
}

void adbms6830_parse_cfga(adbms6830_driver_t* dev, uint8_t *data)
{
	if(!adbms6830_topology_valid(dev) || (data == NULL))
	{
		return;
	}

	adbms6830_asic *ic = dev->ics;
	  uint8_t address = 0;
	  for(uint8_t curr_ic = 0; curr_ic < dev->num_ics; curr_ic++)
	  {
	    memcpy(&ic[curr_ic].configa.rx_data[0], &data[address], RX_DATA); /* dst , src , size */
	    address = ((curr_ic+1) * (RX_DATA));

	    ic[curr_ic].rx_cfga.cth = (ic[curr_ic].configa.rx_data[0] & 0x07);
	    ic[curr_ic].rx_cfga.refon   = (ic[curr_ic].configa.rx_data[0] & 0x80) >> 7;

	    ic[curr_ic].rx_cfga.flag_d  = (ic[curr_ic].configa.rx_data[1] & 0xFF);

	    ic[curr_ic].rx_cfga.soakon   = (ic[curr_ic].configa.rx_data[2] & 0x80) >> 7;
	    ic[curr_ic].rx_cfga.owrng    = (((ic[curr_ic].configa.rx_data[2] & 0x40) >> 6));
	    ic[curr_ic].rx_cfga.owa    = ( (ic[curr_ic].configa.rx_data[2] & 0x38) >> 3);

	    ic[curr_ic].rx_cfga.gpo        = ( (ic[curr_ic].configa.rx_data[3] & 0xFF)| ((ic[curr_ic].configa.rx_data[4] & 0x03) << 8) );

	    ic[curr_ic].rx_cfga.snap   = ((ic[curr_ic].configa.rx_data[5] & 0x20) >> 5);
	    ic[curr_ic].rx_cfga.mute_st   = ((ic[curr_ic].configa.rx_data[5] & 0x10) >> 4);
	    ic[curr_ic].rx_cfga.comm_bk   = ((ic[curr_ic].configa.rx_data[5] & 0x08) >> 3);
	    ic[curr_ic].rx_cfga.fc   = ((ic[curr_ic].configa.rx_data[5] & 0x07) >> 0);
	  }
}

void adbms6830_parse_cfgb(adbms6830_driver_t* dev, uint8_t *data)
{
	if(!adbms6830_topology_valid(dev) || (data == NULL))
	{
		return;
	}

	adbms6830_asic *ic = dev->ics;
	  uint8_t address = 0;
	  for(uint8_t curr_ic = 0; curr_ic < dev->num_ics; curr_ic++)
	  {
	    memcpy(&ic[curr_ic].configb.rx_data[0], &data[address], RX_DATA); /* dst , src , size */
	    address = ((curr_ic+1) * (RX_DATA));

	    ic[curr_ic].rx_cfgb.vuv = ((ic[curr_ic].configb.rx_data[0])  | ((ic[curr_ic].configb.rx_data[1] & 0x0F) << 8));
	    ic[curr_ic].rx_cfgb.vov  = (ic[curr_ic].configb.rx_data[2]<<4)+((ic[curr_ic].configb.rx_data[1] &0xF0)>>4)  ;
	    ic[curr_ic].rx_cfgb.dtmen = (((ic[curr_ic].configb.rx_data[3] & 0x80) >> 7));
	    ic[curr_ic].rx_cfgb.dtrng= ((ic[curr_ic].configb.rx_data[3] & 0x40) >> 6);
	    ic[curr_ic].rx_cfgb.dcto   = ((ic[curr_ic].configb.rx_data[3] & 0x3F));
	    ic[curr_ic].rx_cfgb.dcc = ((ic[curr_ic].configb.rx_data[4]) | ((ic[curr_ic].configb.rx_data[5] & 0xFF) << 8));
	  }
}

void adbms6830_srst(adbms6830_driver_t *dev)
{
	if(dev != NULL)
	{
		dev->continuous_c_running = false;
	}
	adbms6830_cmd(dev, adbms6830_SRST);
}

static cell_result_t adbms6830_verify_mute_state(adbms6830_driver_t *dev,
                                                      bool expected_muted)
{
    cell_result_t status;
    uint16_t expected_mask;
    uint16_t matched_mask = 0u;

    if(!adbms6830_topology_valid(dev))
    {
        return CELL_ERROR;
    }

    expected_mask = adbms6830_expected_ic_mask(dev);
    status = adbms6830_rd48_checked(dev, adbms6830_RDCFGA, shared_buf);
    if(status != CELL_OK)
    {
        return status;
    }
    if(!adbms6830_last_read_integrity_ok(dev))
    {
        return CELL_ERROR;
    }
    adbms6830_parse_cfga(dev, shared_buf);
    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        bool actual = (dev->ics[ic].rx_cfga.mute_st != 0u);
        if(actual == expected_muted)
        {
            matched_mask |= (uint16_t)(1u << ic);
        }
    }
    return (matched_mask == expected_mask) ? CELL_OK : CELL_ERROR;
}

cell_result_t adbms6830_mute_checked(adbms6830_driver_t *dev)
{
    cell_result_t status;
    bool session_owned = false;
    if(!adbms6830_topology_valid(dev))
    {
        return CELL_ERROR;
    }
    status = adbms6830_read_session_begin(dev, &session_owned);
    if(status == CELL_OK)
    {
        status = adbms6830_cmd_checked(dev, adbms6830_MUTE);
    }
    if(status == CELL_OK)
    {
        status = adbms6830_verify_mute_state(dev, true);
        if(status != CELL_OK)
        {
            adbms6830_increment_u32_sat(&dev->health.mute_verify_fail_count);
        }
    }
    if(status == CELL_OK)
    {
        adbms6830_increment_u32_sat(&dev->health.mute_count);
    }
    else
    {
        adbms6830_increment_u32_sat(&dev->health.mute_fail_count);
    }
    adbms6830_read_session_end(dev, session_owned);
    return status;
}

cell_result_t adbms6830_unmute_checked(adbms6830_driver_t *dev)
{
    cell_result_t status;
    bool session_owned = false;
    if(!adbms6830_topology_valid(dev))
    {
        return CELL_ERROR;
    }
    status = adbms6830_read_session_begin(dev, &session_owned);
    if(status == CELL_OK)
    {
        status = adbms6830_cmd_checked(dev, adbms6830_UNMUTE);
    }
    if(status == CELL_OK)
    {
        status = adbms6830_verify_mute_state(dev, false);
        if(status != CELL_OK)
        {
            adbms6830_increment_u32_sat(&dev->health.unmute_verify_fail_count);
        }
    }
    if(status == CELL_OK)
    {
        adbms6830_increment_u32_sat(&dev->health.unmute_count);
    }
    else
    {
        adbms6830_increment_u32_sat(&dev->health.unmute_fail_count);
    }
    adbms6830_read_session_end(dev, session_owned);
    return status;
}

cell_result_t adbms6830_config_write_readback_cycle(
    adbms6830_driver_t *dev,
    adbms6830_config_cycle_result_t *result)
{
    cell_result_t first_error = CELL_OK;
    const adbms6830_diag_health_t *health;

    if(!adbms6830_topology_valid(dev) || (result == NULL))
    {
        return CELL_ERROR;
    }

    memset(result, 0, sizeof(*result));
    result->write_cfga_status = CELL_ERROR;
    result->write_cfgb_status = CELL_ERROR;
    result->readback_status = CELL_ERROR;
    result->overall_status = CELL_ERROR;

    /* Never turn a configuration stress test into a balancing command. */
    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        bool discharge_nonzero = (dev->ics[ic].tx_cfgb.dcc != 0u);
        for(uint8_t cell = 0u; cell < PWMA; cell++)
        {
            discharge_nonzero = discharge_nonzero ||
                                (dev->ics[ic].PwmA.pwma[cell] != 0u);
        }
        for(uint8_t cell = 0u; cell < PWMB; cell++)
        {
            discharge_nonzero = discharge_nonzero ||
                                (dev->ics[ic].PwmB.pwmb[cell] != 0u);
        }
        if(discharge_nonzero)
        {
            result->discharge_nonzero_mask |= (uint16_t)(1u << ic);
        }
    }

    if(result->discharge_nonzero_mask != 0u)
    {
        return CELL_ERROR;
    }

    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_CONFIG_STRESS;
    }

    result->write_cfga_status = adbms6830_wrcfga_checked(dev);
    if(result->write_cfga_status != CELL_OK)
    {
        first_error = result->write_cfga_status;
    }

    result->write_cfgb_status = adbms6830_wrcfgb_checked_reason(
        dev, ADBMS6830_CFGB_WRITE_CONFIG_STRESS);
    if((result->write_cfgb_status != CELL_OK) && (first_error == CELL_OK))
    {
        first_error = result->write_cfgb_status;
    }

    result->readback_status = adbms6830_verify_config_readback(dev);
    if((result->readback_status != CELL_OK) && (first_error == CELL_OK))
    {
        first_error = result->readback_status;
    }

    health = adbms6830_diag_health_get(dev);
    if(health != NULL)
    {
        result->cfga_mismatch_mask = health->configa_mismatch_mask;
        result->cfgb_mismatch_mask = health->configb_mismatch_mask;
    }

    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        if(dev->ics[ic].rx_cfgb.dcc != 0u)
        {
            result->discharge_nonzero_mask |= (uint16_t)(1u << ic);
        }
    }
    if((result->discharge_nonzero_mask != 0u) && (first_error == CELL_OK))
    {
        first_error = CELL_ERROR;
    }

    result->overall_status = first_error;
    adbms6830_diag_note_status(dev, ADBMS6830_SPI_OP_CONFIG_STRESS, first_error);
    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_CONFIG_STRESS;
        dev->spi_debug.last_status = first_error;
    }
    return first_error;
}

cell_result_t adbms6830_recovery_check(adbms6830_driver_t *dev)
{
    adbms6830_recovery_debug_t *dbg;
    adbms6830_config_cycle_result_t config_result;
    const adbms6830_diag_health_t *health;
    cell_result_t first_error = CELL_OK;
    uint16_t monitored_mask;

    if(!adbms6830_topology_valid(dev))
    {
        return CELL_ERROR;
    }

    dbg = &dev->recovery_debug;
    memset(dbg, 0, sizeof(*dbg));
    dbg->wake_status = CELL_ERROR;
    dbg->sid_status = CELL_ERROR;
    dbg->write_cfga_status = CELL_ERROR;
    dbg->write_cfgb_status = CELL_ERROR;
    dbg->config_status = CELL_ERROR;
    dbg->diagnostic_status = CELL_ERROR;
    dbg->cadc_status = CELL_ERROR;
    dbg->overall_status = CELL_ERROR;

    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_RECOVERY;
    }

    dbg->wake_status = adbms6830_wakeup_checked(dev);
    if(dbg->wake_status != CELL_OK)
    {
        first_error = dbg->wake_status;
    }

    dbg->sid_status = adbms6830_read_sid(dev);
    if((dbg->sid_status != CELL_OK) && (first_error == CELL_OK))
    {
        first_error = dbg->sid_status;
    }

    memset(&config_result, 0, sizeof(config_result));
    dbg->config_status = adbms6830_config_write_readback_cycle(dev, &config_result);
    dbg->write_cfga_status = config_result.write_cfga_status;
    dbg->write_cfgb_status = config_result.write_cfgb_status;
    if((dbg->config_status != CELL_OK) && (first_error == CELL_OK))
    {
        first_error = dbg->config_status;
    }

    dbg->diagnostic_status = adbms6830_refresh_diagnostics(dev);
    if((dbg->diagnostic_status != CELL_OK) && (first_error == CELL_OK))
    {
        first_error = dbg->diagnostic_status;
    }

    dbg->cadc_status = adbms6830_capture_c_adc(dev);
    if((dbg->cadc_status != CELL_OK) && (first_error == CELL_OK))
    {
        first_error = dbg->cadc_status;
    }

    health = adbms6830_diag_health_get(dev);
    if(health != NULL)
    {
        dbg->sid_valid_mask = health->sid_valid_ic_mask;
        dbg->config_mismatch_mask = health->config_mismatch_mask;
        dbg->reference_fault_mask =
            (uint16_t)(health->reference_invalid_ic_mask |
                       health->reference_fault_ic_mask);
        dbg->status_fault_mask =
            (uint16_t)(health->status_invalid_ic_mask |
                       health->status_fault_ic_mask);
    }

    monitored_mask = adbms6830_monitored_cell_mask(dev);
    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        if((dev->last_cell_updated_mask[ic] & monitored_mask) == monitored_mask)
        {
            dbg->cadc_valid_ic_mask |= (uint16_t)(1u << ic);
        }
    }

    dbg->overall_status = first_error;
    adbms6830_diag_note_status(dev, ADBMS6830_SPI_OP_RECOVERY, first_error);
    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_RECOVERY;
        dev->spi_debug.last_status = first_error;
    }
    return first_error;
}

static uint32_t adbms6830_fnv1a_byte(uint32_t hash, uint8_t value)
{
    hash ^= value;
    hash *= 16777619u;
    return hash;
}

static uint32_t adbms6830_config_fingerprint(const adbms6830_driver_t *dev,
                                             bool readback)
{
    uint32_t hash = 2166136261u;

    if(!adbms6830_topology_valid(dev))
    {
        return 0u;
    }

    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        const uint8_t *cfga = readback ? dev->ics[ic].configa.rx_data :
                                         dev->ics[ic].configa.tx_data;
        const uint8_t *cfgb = readback ? dev->ics[ic].configb.rx_data :
                                         dev->ics[ic].configb.tx_data;

        hash = adbms6830_fnv1a_byte(hash, ic);
        for(uint8_t byte = 0u; byte < TX_DATA; byte++)
        {
            hash = adbms6830_fnv1a_byte(hash,
                adbms6830_cfga_config_byte(byte, cfga[byte]));
        }
        for(uint8_t byte = 0u; byte < TX_DATA; byte++)
        {
            hash = adbms6830_fnv1a_byte(hash, cfgb[byte]);
        }
    }

    return hash;
}

uint32_t adbms6830_config_expected_fingerprint(const adbms6830_driver_t *dev)
{
    return adbms6830_config_fingerprint(dev, false);
}

uint32_t adbms6830_config_readback_fingerprint(const adbms6830_driver_t *dev)
{
    return adbms6830_config_fingerprint(dev, true);
}
