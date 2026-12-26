/*
 * accumulator.c
 *
 *  Created on: Feb 1, 2024
 *      Author: Mahad Faisal* (current implementation, 2026)
 *      First version by: Cole Bardin
 */

#include "logic/cells/accumulator_internal.h"
#include "config/ams_build_profile.h"
#include "logic/cells/thermistor_model.h"
#include <math.h>
#include <string.h>
#include "cmsis_os2.h"

static uint8_t sensor_num = 0;

uint8_t accumulator_configured_smb_count(const accumulator_t *dev)
{
    if((dev == NULL) ||
       (dev->smb.ics == NULL) ||
       (dev->smb.num_ics <= 0) ||
       (dev->smb.num_ics > NSMBS) ||
       (dev->smb.num_ics > (int)ADBMS6830_MAX_TRACKED_ICS) ||
       (dev->smb.ics_capacity < (uint8_t)dev->smb.num_ics))
    {
        return 0u;
    }

    return (uint8_t)dev->smb.num_ics;
}

bool accumulator_final_ring_topology_valid(const accumulator_t *dev)
{
    if((dev == NULL) ||
       (dev->smb.num_ics != NSMBS) ||
       (dev->smb.physical_chain_count != (uint8_t)ACCUMULATOR_PHYSICAL_CHAIN_COUNT) ||
       (dev->smb.ics_capacity != NSMBS) ||
       (dev->smb.ics != dev->smb_ics) ||
       (dev->smb.string != ACCUMULATOR_SMB_STRING) ||
       (dev->smb.write_string != ACCUMULATOR_SMB_STRING) ||
       (cell_board_of(&dev->smb) != &dev->smb_board) ||
       (dev->smb_board.timer == NULL) ||
       !cell_board_wired(&dev->smb_board))
    {
        return false;
    }

    if(AMS_ENABLE_APM_2950 && !AMS_HIL_REPLACE_ADBMS &&
      ((dev->apm.num_ics != NAPMS) ||
       (dev->apm.ics_capacity != NAPMS) ||
       (dev->apm.ics != dev->apm_ics) ||
       (dev->apm.string != STRING_B) ||
       (dev->apm.write_string != STRING_B) ||
       (dev->apm.hspi != dev->smb_board.end[STRING_A].handle) ||
       (dev->apm.htim != dev->smb_board.timer) ||
       (dev->apm.cs_port[STRING_A] != dev->smb_board.end[STRING_A].cs_port) ||
       (dev->apm.cs_port[STRING_B] != dev->smb_board.end[STRING_B].cs_port) ||
       (dev->apm.cs_pin[STRING_A] != dev->smb_board.end[STRING_A].cs_pin) ||
       (dev->apm.cs_pin[STRING_B] != dev->smb_board.end[STRING_B].cs_pin)))
    {
        return false;
    }

    return true;
}

int smb_read_voltage(adbms6830_driver_t* dev);
int smb_prepare_temp(adbms6830_driver_t* dev);

static void accumulator_invalidate_apm_sample(accumulator_t *dev)
{
	if(dev == NULL)
	{
		return;
	}

	/* Preserve the last numeric sample and timestamp for post-fault analysis,
	 * but never leave them advertised as belonging to the current scan. */
	dev->apm.health.sample_valid = false;
	dev->apm.health.current_valid = false;
	dev->apm.health.pack_voltage_valid = false;
	dev->apm.health.counter_advanced = false;
}

static cell_config_t smb_settings(void)
{
	return cell_board_settings(NSMBS, (uint8_t)ACCUMULATOR_PHYSICAL_CHAIN_COUNT, NCELLS,
	                           ACCUMULATOR_SMB_STRING);
}

/* cell_start() and what the AMS makes of it. */
static void smb_start(accumulator_t *dev, const cell_waits_t *waits)
{
	const cell_config_t settings = smb_settings();
	bool usable;

	memset(dev->smb_ics, 0, sizeof(dev->smb_ics));
	dev->smb_init_status = cell_start(&dev->smb, &settings, dev->smb_ics, NSMBS,
	                                  &cell_board_port, &dev->smb_board, waits, &usable);
	dev->smb_transport_ready = usable && dev->delay_timer_ready;
	dev->smb_ready = (dev->smb_init_status == CELL_OK);
	if(dev->smb_ready)
	{
		dev->smb_transport_ready = true;
	}
}

bool accumulator_restart_smb(accumulator_t *dev,
                             adbms6830_cooperative_wait_fn_t wait_fn,
                             adbms6830_time_us_fn_t time_fn,
                             void *ctx)
{
    if(AMS_ENABLE_APM_2950 || AMS_HIL_REPLACE_ADBMS || AMS_APM_STANDALONE_EVAL_BENCH || (dev == NULL) || (cell_board_spi(&dev->smb) == NULL) || !dev->delay_timer_ready)
    {
        return false;
    }

    adbms_spi_lock();
    dev->smb_transport_ready = false;
    dev->smb_ready = false;
    dev->balance.off_checked = false;
    const cell_waits_t waits = {wait_fn, time_fn, ctx};
    smb_start(dev, &waits);
    if(dev->smb_transport_ready &&
       (!accumulator_final_ring_topology_valid(dev) ||
        (accumulator_emergency_balance_inhibit(dev, ACCUMULATOR_BALANCE_INHIBIT_CONFIG) != 0)))
    {
        dev->smb_transport_ready = false;
        dev->smb_ready = false;
        dev->smb_init_status = CELL_ERROR;
    }
    adbms_spi_unlock();
    return dev->smb_transport_ready;
}

bool accumulator_rewrite_chip_settings(accumulator_t *dev, uint8_t ic)
{
    if(!dev->delay_timer_ready || !accumulator_final_ring_topology_valid(dev))
    {
        return false;
    }
    /* If the first write fails, what is known about balancing stays as it was. */
    const bool ok = cell_restore_chip(&dev->smb, ic, &dev->balance) == CELL_OK;
    if(ok || !dev->balance.off_checked)
    {
        dev->last_balance_inhibit_reason = (uint8_t)ACCUMULATOR_BALANCE_INHIBIT_CONFIG;
    }
    return ok;
}

void accumulator_init(accumulator_t *dev,
				      SPI_HandleTypeDef *hspi,
					  GPIO_TypeDef *cs_port_a,
					  GPIO_TypeDef *cs_port_b,
					  uint16_t cs_pin_a,
					  uint16_t cs_pin_b,
					  TIM_HandleTypeDef* htim)
{
	TIM_HandleTypeDef *ready_timer = NULL;

	if(dev == NULL)
	{
		return;
    }

	dev->total_volt = 0;
	dev->observed_sum_volt = 0.0f;
	dev->max_temp = 0.0f;
	dev->avg_temp = 0.0f;
	dev->max_volt = 0.0f;
	dev->min_volt = 0.0f;
	dev->valid_voltage_count = 0u;
	dev->valid_temp_count = 0u;
	dev->updated_temp_count = 0u;
	dev->usable_temp_count = 0u;
	dev->stale_temp_count = 0u;
	dev->invalid_temp_count = 0u;
	dev->temp_open_count = 0u;
	dev->temp_short_count = 0u;
	dev->temp_jump_count = 0u;
	dev->temp_rate_rise_count = 0u;
	dev->max_temp_deci_c = 0;
	dev->min_temp_deci_c = 0;
	dev->filtered_max_temp_deci_c = 0;
	dev->filtered_min_temp_deci_c = 0;
	dev->filtered_avg_temp_deci_c = 0;
	dev->temp_max_rate_deci_c_per_s = 0;
	dev->max_temp_seg = 0u;
	dev->max_temp_sensor = 0u;
	dev->min_temp_seg = 0u;
	dev->min_temp_sensor = 0u;
	dev->temp_max_rate_seg = 0u;
	dev->temp_max_rate_sensor = 0u;
	dev->temp_full_updated = false;
	dev->temp_full_usable = false;
	dev->temp_startup_scan_complete = false;
	memset(dev->temp_deci_c, 0, sizeof(dev->temp_deci_c));
	memset(dev->temp_raw_code, 0, sizeof(dev->temp_raw_code));
	memset(dev->temp_filtered_deci_c, 0, sizeof(dev->temp_filtered_deci_c));
	memset(dev->temp_sensor_valid, 0, sizeof(dev->temp_sensor_valid));
	memset(dev->temp_filter_valid_mask, 0, sizeof(dev->temp_filter_valid_mask));
	memset(dev->temp_last_update_ms, 0, sizeof(dev->temp_last_update_ms));
	memset(dev->temp_consecutive_misses, 0, sizeof(dev->temp_consecutive_misses));
    memset(dev->temp_failed_visits, 0, sizeof(dev->temp_failed_visits));
    dev->temp_step_last_ms = 0u;
    dev->temp_step_max_ms = 0u;
    dev->temp_visit_generation_consumed = dev->smb.temp_visit_generation;
    memset(dev->temp_sample_generation_consumed, 0, sizeof(dev->temp_sample_generation_consumed));
    memset(dev->temp_seen_mask, 0, sizeof(dev->temp_seen_mask));
    memset(dev->temp_sample_status, 0, sizeof(dev->temp_sample_status));
    memset(dev->temp_sweep_seen_mask, 0, sizeof(dev->temp_sweep_seen_mask));
    dev->temp_sweep_count = 0u;
    dev->temp_last_sweep_tick = 0u;
    dev->temp_last_sweep_span_ms = 0u;
    dev->temp_sweep_start_tick = 0u;
    dev->temp_sweep_started = false;
    dev->temp_oldest_required_age_ms = UINT32_MAX;
    dev->temp_stats_tick = 0u;
    memset(dev->smb.temp_scheduled_mask, 0, sizeof(dev->smb.temp_scheduled_mask));
    memset(dev->smb.temp_attempted_mask, 0, sizeof(dev->smb.temp_attempted_mask));
    memset(dev->smb.temp_capture_tick_valid_mask, 0,
           sizeof(dev->smb.temp_capture_tick_valid_mask));
	memset(dev->updated_temp_mask, 0, sizeof(dev->updated_temp_mask));
	memset(dev->usable_temp_mask, 0, sizeof(dev->usable_temp_mask));
	memset(dev->stale_temp_mask, 0, sizeof(dev->stale_temp_mask));
	memset(dev->invalid_temp_mask, 0, sizeof(dev->invalid_temp_mask));
	memset(dev->temp_open_mask, 0, sizeof(dev->temp_open_mask));
	memset(dev->temp_short_mask, 0, sizeof(dev->temp_short_mask));
	memset(dev->temp_jump_mask, 0, sizeof(dev->temp_jump_mask));
	memset(dev->temp_rate_rise_mask, 0, sizeof(dev->temp_rate_rise_mask));
	dev->updated_voltage_count = 0u;
	dev->usable_voltage_count = 0u;
	dev->stale_voltage_count = 0u;
	dev->pec_fail_cell_count = 0u;
	dev->voltage_jump_cell_count = 0u;
	dev->voltage_stuck_cell_count = 0u;
	dev->voltage_max_delta_mv = 0u;
	dev->max_voltage_mv = 0u;
	dev->min_voltage_mv = 0u;
	dev->max_voltage_seg = 0u;
	dev->max_voltage_cell = 0u;
	dev->min_voltage_seg = 0u;
	dev->min_voltage_cell = 0u;
	dev->voltage_max_delta_seg = 0u;
	dev->voltage_max_delta_cell = 0u;
	dev->voltage_full_updated = false;
	dev->voltage_full_usable = false;
	dev->voltage_startup_scan_complete = false;
	dev->delay_timer_ready = false;
	dev->delay_timer_status = HAL_ERROR;
	dev->smb_transport_ready = false;
	dev->smb_ready = false;
	dev->smb_init_status = CELL_ERROR;
	dev->apm_ready = false;
	dev->apm_init_status = HAL_ERROR;
	dev->apm_full_ring_awake_token = false;
    dev->balance.muted = false;
    dev->balance.off_checked = false;
    dev->balance.on = false;
    dev->last_balance_inhibit_reason = (uint8_t)ACCUMULATOR_BALANCE_INHIBIT_NONE;
	memset(dev->cell_voltage_mv, 0, sizeof(dev->cell_voltage_mv));
    memset(dev->cell_voltage_avg8_mv, 0, sizeof(dev->cell_voltage_avg8_mv));
    memset(dev->cell_voltage_iir_mv, 0, sizeof(dev->cell_voltage_iir_mv));
    memset(dev->avg8_usable_voltage_mask, 0, sizeof(dev->avg8_usable_voltage_mask));
    memset(dev->iir_usable_voltage_mask, 0, sizeof(dev->iir_usable_voltage_mask));
	memset(dev->cell_voltage_valid, 0, sizeof(dev->cell_voltage_valid));
	memset(dev->cell_voltage_last_update_ms, 0, sizeof(dev->cell_voltage_last_update_ms));
	memset(dev->cell_voltage_consecutive_misses, 0, sizeof(dev->cell_voltage_consecutive_misses));
	memset(dev->cell_voltage_same_count, 0, sizeof(dev->cell_voltage_same_count));
	memset(dev->hil_cell_last_update_ms, 0, sizeof(dev->hil_cell_last_update_ms));
	memset(dev->hil_temp_last_update_ms, 0, sizeof(dev->hil_temp_last_update_ms));
	memset(dev->hil_cell_seen_mask, 0, sizeof(dev->hil_cell_seen_mask));
	memset(dev->hil_temp_seen_mask, 0, sizeof(dev->hil_temp_seen_mask));
	memset(dev->updated_voltage_mask, 0, sizeof(dev->updated_voltage_mask));
	memset(dev->usable_voltage_mask, 0, sizeof(dev->usable_voltage_mask));
	memset(dev->pec_fail_voltage_mask, 0, sizeof(dev->pec_fail_voltage_mask));
	memset(dev->stale_voltage_mask, 0, sizeof(dev->stale_voltage_mask));
	memset(dev->voltage_jump_mask, 0, sizeof(dev->voltage_jump_mask));
	memset(dev->voltage_stuck_mask, 0, sizeof(dev->voltage_stuck_mask));

	if(htim != NULL)
    {
		dev->delay_timer_status = HAL_TIM_Base_Start(htim);
		if(dev->delay_timer_status == HAL_OK)
		{
			dev->delay_timer_ready = true;
			ready_timer = htim;
		}
    }

#if AMS_APM_STANDALONE_EVAL_BENCH
	/* Standalone APM evaluation image: no SMB is connected to the isoSPI
	 * chain.  Keep all SMB readiness false instead of spending startup time on
	 * a device that is deliberately absent. */
	memset(&dev->smb, 0, sizeof(dev->smb));
	memset(dev->smb_ics, 0, sizeof(dev->smb_ics));
	dev->smb_init_status = CELL_ERROR;
	dev->smb_transport_ready = false;
	dev->smb_ready = false;
#else
	/* Temporary low-voltage chain: one SMB reached through the ADBMS6822
	 * evaluation board on String B / CS_B.  No APM is present. */
	cell_board_set(&dev->smb_board, hspi, cs_port_a, cs_pin_a, cs_port_b, cs_pin_b, ready_timer);
	smb_start(dev, NULL);


#endif

	/* APM initialization supports both the final mixed ring and this dedicated
	 * single-device evaluation image.  The standalone path may reset the chain
	 * because no SMB is present; the mixed-ring path must not reset the SMBs
	 * whose configuration was already verified above. */
	memset(&dev->apm, 0, sizeof(dev->apm));
	memset(dev->apm_ics, 0, sizeof(dev->apm_ics));
#if AMS_ENABLE_APM_2950 && !AMS_HIL_REPLACE_ADBMS
#if AMS_APM_STANDALONE_EVAL_BENCH
	dev->apm_init_status = adbms2950_init_mixed_chain(&dev->apm,
	                                                   NAPMS,
	                                                   dev->apm_ics,
	                                                   NAPMS,
	                                                   hspi,
	                                                   cs_port_a,
	                                                   cs_port_b,
	                                                   cs_pin_a,
	                                                   cs_pin_b,
	                                                   ready_timer,
	                                                   STRING_B,
	                                                   true,
	                                                   false);
	if(dev->apm_init_status == HAL_OK)
	{
		/* The ADI evaluation board uses a 50 uohm shunt. */
		dev->apm_init_status = adbms2950_set_calibration_profile(
			&dev->apm, ADBMS2950_CAL_PROFILE_EVAL_BASIC);
	}
#else
	if(dev->smb_ready)
	{
		dev->apm_init_status = adbms2950_init_mixed_chain(&dev->apm,
		                                                   NAPMS,
		                                                   dev->apm_ics,
		                                                   NAPMS,
		                                                   hspi,
		                                                   cs_port_a,
		                                                   cs_port_b,
		                                                   cs_pin_a,
		                                                   cs_pin_b,
		                                                   ready_timer,
		                                                   STRING_B,
		                                                   false,
		                                                   AMS_APM_ENABLE_HV_DIVIDERS != 0);
		/* The mixed commands can affect the shared ADBMS6830 command counters.
		 * Seed each SMB prediction from its next valid packet. */
		cell_forget_counters(&dev->smb);
	}
#endif
#endif

	dev->apm_ready = (dev->apm_init_status == HAL_OK);

    /* Startup is not balance-safe merely because the configuration baseline
     * read clean.  Perform this after mixed-ring binding so the final topology
     * invariant is valid even when an ADBMS2950 is physically present. */
    if(dev->smb_transport_ready && accumulator_final_ring_topology_valid(dev))
    {
        if(accumulator_emergency_balance_inhibit(
               dev, ACCUMULATOR_BALANCE_INHIBIT_CONFIG) != 0)
        {
            dev->smb_ready = false;
            dev->smb_init_status = CELL_ERROR;
        }
    }
}

int accumulator_read_volt(accumulator_t *dev)
{
	bool compatible_adi1_sent = false;
	int status;

	if((dev == NULL) || !dev->smb_transport_ready ||
	   !accumulator_final_ring_topology_valid(dev))
	{
		if(dev != NULL)
		{
			dev->apm_full_ring_awake_token = false;
		}
		return -1;
	}
	dev->apm_full_ring_awake_token = false;

	/* Serialize the complete wake/convert/read/parse sequence.  The ADBMS
	 * driver uses shared scratch buffers, so locking only the final HAL
	 * transfer is not sufficient. */
	adbms_spi_lock();
	status = cell_read_cells(&dev->smb, &compatible_adi1_sent) == CELL_OK ? 0 : -1;
	if(compatible_adi1_sent && dev->apm_ready)
	{
		/* The ADBMS6830 ADCV encoding is a compatible ADI1 command on the
		 * ADBMS2950.  It resets I1CNT/I1PHA even if a later cell-voltage read
		 * fails, so start the new freshness epoch immediately after the command
		 * was accepted rather than conditioning it on the complete scan. */
		adbms2950_note_compatible_adi1(&dev->apm);
	}
	else if((status != 0) && dev->apm_ready)
	{
		/* No compatible ADI1 reached the APM, but the coordinated scan still
		 * failed. Do not carry a prior-cycle advisory sample forward as valid. */
		accumulator_invalidate_apm_sample(dev);
	}
	dev->apm_full_ring_awake_token = (status == 0) && dev->apm_ready;
	adbms_spi_unlock();

	return status;
}

int accumulator_read_apm(accumulator_t *dev, uint32_t now_ms)
{
	HAL_StatusTypeDef status;

#if AMS_APM_STANDALONE_EVAL_BENCH
	/* Dedicated one-device evaluation chain.  No SMB wake token or external
	 * command-counter bookkeeping exists in this topology; serialize the
	 * complete coherent sample against CLI traffic and read the APM directly. */
	if((dev == NULL) || !dev->apm_ready ||
	   !dev->apm.health.initialized ||
	   (dev->apm.hspi == NULL) ||
	   (dev->apm.htim == NULL) ||
	   (dev->apm.string != STRING_B) ||
	   (dev->apm.write_string != STRING_B))
	{
		if(dev != NULL)
		{
			accumulator_invalidate_apm_sample(dev);
		}
		return -1;
	}

	adbms_spi_lock();
	status = adbms2950_read_primary_sample(&dev->apm, now_ms);
	adbms_spi_unlock();
#else
	if((dev == NULL) || !dev->smb_ready || !dev->apm_ready ||
	   !accumulator_final_ring_topology_valid(dev))
	{
		return -1;
	}

	adbms_spi_lock();
	if(!dev->apm_full_ring_awake_token)
	{
		accumulator_invalidate_apm_sample(dev);
		adbms_spi_unlock();
		return -1;
	}
	/* Consume before issuing any command: retries must first re-prove that the
	 * complete physical ring is awake. */
	dev->apm_full_ring_awake_token = false;
	status = adbms2950_read_primary_sample(&dev->apm, now_ms);
	if(status == HAL_OK)
	{
		/* This production path follows a successful SMB scan, so the complete
		 * ring is awake. UNSNAP + SNAP + UNSNAP are compatible broadcast
		 * commands and advance all five SMB command-counter predictions. */
		cell_note_commands(
			&dev->smb,
			ADBMS2950_SHARED_COUNTER_INCREMENTS_PER_SAMPLE);
	}
	else
	{
		cell_forget_counters(&dev->smb);
	}
	adbms_spi_unlock();
#endif
	return (status == HAL_OK) ? 0 : -1;
}

int smb_read_voltage(adbms6830_driver_t* dev)
{
	return cell_read_cells(dev, NULL) == CELL_OK ? 0 : -1;
}

int accumulator_run_c_open_wire_diagnostic(
    accumulator_t *dev,
    adbms6830_open_wire_result_t *result)
{
    adbms6830_open_wire_result_t local = {0};
    const adbms6830_diag_health_t *health;
    bool compatible_adi1_sent = false;
    int restore_result;

    local.path = ADBMS6830_OPEN_WIRE_PATH_C;
    local.diagnostic_status = CELL_ERROR;
    local.restore_status = CELL_ERROR;

    if((dev == NULL) || !dev->smb_transport_ready ||
       !accumulator_final_ring_topology_valid(dev) ||
       accumulator_balance_shadow_active(dev))
    {
        if(result != NULL)
        {
            *result = local;
        }
        return -1;
    }

    adbms_spi_lock();
    dev->apm_full_ring_awake_token = false;
    local.diagnostic_status = cell_self_test(&dev->smb, CELL_TEST_CELL_WIRES, 0u);

    health = cell_health(&dev->smb);
    if(health != NULL)
    {
        local.incomplete_ic_mask = health->open_wire_incomplete_ic_mask;
        local.fault_ic_mask = health->open_wire_fault_ic_mask;
        for(uint8_t ic = 0u; ic < (uint8_t)dev->smb.num_ics; ic++)
        {
            local.cell_fault_mask[ic] = health->open_wire_cell_fault_mask[ic];
        }
    }
    local.complete = (local.incomplete_ic_mask == 0u);

    /* The diagnostic C conversions are never allowed to become the published
     * voltage image. Restore a normal checked conversion even after a detected
     * open or a failed diagnostic transaction. */
    restore_result = cell_read_cells(&dev->smb, &compatible_adi1_sent) == CELL_OK ? 0 : -1;
    local.restore_status = (restore_result == 0) ? CELL_OK : CELL_ERROR;
    local.restored_normal_c_image = (restore_result == 0);
    dev->smb.health.open_wire_last_restore_status = local.restore_status;
    if(dev->smb.health.open_wire_restore_count != UINT32_MAX)
    {
        dev->smb.health.open_wire_restore_count++;
    }
    if(restore_result != 0)
    {
        if(dev->smb.health.open_wire_restore_fail_count != UINT32_MAX)
        {
            dev->smb.health.open_wire_restore_fail_count++;
        }
        accumulator_invalidate_cell_voltage_authority(dev);
    }

    if(compatible_adi1_sent && dev->apm_ready)
    {
        adbms2950_note_compatible_adi1(&dev->apm);
    }
    else if((restore_result != 0) && dev->apm_ready)
    {
        accumulator_invalidate_apm_sample(dev);
    }
    dev->apm_full_ring_awake_token = (restore_result == 0) && dev->apm_ready;
    adbms_spi_unlock();

    /* Same clock as the scan path (adbms_task: osKernelGetTickCount): a HAL
     * stamp here made cell ages wrap negative (huge) in the next snapshot. */
    accumulator_update_voltage_stats_at(dev, osKernelGetTickCount());
    if(result != NULL)
    {
        *result = local;
    }

    return ((local.diagnostic_status == CELL_OK) &&
            local.complete &&
            (local.fault_ic_mask == 0u) &&
            local.restored_normal_c_image) ? 0 : -1;
}

/* The next of the 8 mux positions: three thermistors of each chip. */
int smb_prepare_temp(adbms6830_driver_t* dev)
{
    if(dev == NULL)
    {
        return -1;
    }

    uint8_t next = sensor_num;
    if(!dev->temp_repeat_visit || (sensor_num == 0u))
    {
        next = (sensor_num % (NTEMPS / ADBMS6830_MUX_COUNT)) + 1u;
    }
    const cell_result_t result = cell_select_thermistors(dev, (uint8_t)(next - 1u));
    if(dev->temp_scheduled_mask[0] != 0u)
    {
        /* The chain was awake: the visit counts, good or bad. */
        sensor_num = next;
        dev->temp_repeat_visit = false;
    }
    return result == CELL_OK ? 0 : -1;
}

int smb_read_temp(adbms6830_driver_t *dev)
{
    if(!dev) return -1;
    if(!dev->temp_prepare_attempted) (void)smb_prepare_temp(dev);
    return cell_read_thermistors(dev) == CELL_OK ? 0 : -1;
}

int accumulator_prepare_temp(accumulator_t *dev)
{
    if(!dev) return -1;
    adbms_spi_lock();
    dev->smb.temp_prepare_attempted=false;
    dev->smb.temp_prepare_ok=false;
    int status=-1;
    if(dev->smb_transport_ready && accumulator_final_ring_topology_valid(dev))
        status=smb_prepare_temp(&dev->smb);
    adbms_spi_unlock();
    return status;
}

int accumulator_read_temp(accumulator_t *dev)
{
    if(dev == NULL)
    {
        return -1;
    }
    uint32_t step_start = osKernelGetTickCount();
    adbms_spi_lock();
    if(!dev->smb.temp_prepare_attempted)
    {
        /* An early topology/transport rejection is not a successful repeat
         * of the preceding step. Clear only current-attempt products. */
        memset(dev->smb.last_temp_updated_mask, 0,
               sizeof(dev->smb.last_temp_updated_mask));
        memset(dev->smb.temp_scheduled_mask, 0,
               sizeof(dev->smb.temp_scheduled_mask));
        memset(dev->smb.temp_attempted_mask, 0,
               sizeof(dev->smb.temp_attempted_mask));
    }
    int status = -1;
    if(dev->smb_transport_ready && accumulator_final_ring_topology_valid(dev))
    {
        status = smb_read_temp(&dev->smb);
    }
    dev->temp_step_last_ms = osKernelGetTickCount() - step_start;
    if(dev->temp_step_last_ms > dev->temp_step_max_ms)
    {
        dev->temp_step_max_ms = dev->temp_step_last_ms;
    }
	adbms_spi_unlock();

	return status;
}

int accumulator_stat_temp(accumulator_t *dev)
{
    if(dev == NULL)
    {
        return -1;
    }

    accumulator_update_temp_stats(dev);
    return 0;
}

static int16_t accumulator_mv_to_code(uint16_t mv)
{
    float volts = (float)mv / 1000.0f;
    float code = (volts / 0.000150f) - 10000.0f;

    if(!isfinite(code))
    {
        return 0;
    }
    if(code >= (float)INT16_MAX)
    {
        return INT16_MAX;
    }
    if(code <= (float)INT16_MIN)
    {
        return INT16_MIN;
    }

    return (int16_t)lroundf(code);
}

static int16_t accumulator_temp_deci_c_to_raw(int16_t deci_c)
{
    int16_t raw = 0;
    float temperature_c = (float)deci_c / 10.0f;

    if(!thermistor_adbms_raw_from_temperature_c(temperature_c,
                                                 THERMISTOR_NOMINAL_VREG_V,
                                                 &raw))
    {
        return THERMISTOR_ADBMS_RESET_CODE;
    }

    return raw;
}

int accumulator_hil_ingest_cell_triplet(accumulator_t *dev,
                                        uint8_t seg,
                                        uint8_t first_cell,
                                        const uint16_t cell_mv[3],
                                        uint32_t now_ms)
{
    if((dev == NULL) || (cell_mv == NULL) || (seg >= NSMBS) || (first_cell >= NCELLS))
    {
        return -1;
    }

    adbms6830_asic *smb_ics = (dev->smb.ics != NULL) ? dev->smb.ics : dev->smb_ics;

    for(uint8_t n = 0u; n < 3u; n++)
    {
        uint8_t cell = (uint8_t)(first_cell + n);
        if(cell >= NCELLS)
        {
            break;
        }

        uint16_t bit = (uint16_t)(1u << cell);
        smb_ics[seg].cell.c_codes[cell] = accumulator_mv_to_code(cell_mv[n]);
        dev->hil_cell_last_update_ms[seg][cell] = now_ms;
        dev->hil_cell_seen_mask[seg] |= bit;
        dev->smb.last_cell_updated_mask[seg] |= bit;
        dev->smb.last_cell_pec_mask[seg] &= (uint16_t)~bit;
    }

    return 0;
}

int accumulator_hil_ingest_temp_triplet(accumulator_t *dev,
                                        uint8_t seg,
                                        uint8_t first_sensor,
                                        const int16_t temp_deci_c[3],
                                        uint32_t now_ms)
{
    if((dev == NULL) || (temp_deci_c == NULL) || (seg >= NSMBS) || (first_sensor >= NTEMPS))
    {
        return -1;
    }

    adbms6830_asic *smb_ics = (dev->smb.ics != NULL) ? dev->smb.ics : dev->smb_ics;

    for(uint8_t n = 0u; n < 3u; n++)
    {
        uint8_t sensor = (uint8_t)(first_sensor + n);
        if(sensor >= NTEMPS)
        {
            break;
        }

        uint32_t bit = (uint32_t)(1UL << sensor);
        smb_ics[seg].temp.raw[sensor] = accumulator_temp_deci_c_to_raw(temp_deci_c[n]);
        dev->hil_temp_last_update_ms[seg][sensor] = now_ms;
        dev->smb.temp_capture_tick_ms[seg][sensor] = now_ms;
        dev->smb.temp_sample_generation[seg][sensor]++;
        dev->smb.temp_capture_tick_valid_mask[seg] |= bit;
        dev->hil_temp_seen_mask[seg] |= bit;
        dev->smb.last_temp_updated_mask[seg] |= bit;
    }

    return 0;
}

void accumulator_hil_refresh_update_masks(accumulator_t *dev,
                                          uint32_t now_ms,
                                          uint32_t timeout_ms)
{
    if(dev == NULL)
    {
        return;
    }

    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        uint16_t cell_mask = 0u;
        uint32_t temp_mask = 0u;

        for(uint8_t cell = 0u; cell < NCELLS; cell++)
        {
            uint16_t bit = (uint16_t)(1u << cell);
            if((dev->hil_cell_seen_mask[seg] & bit) != 0u)
            {
                uint32_t age_ms = (uint32_t)(now_ms - dev->hil_cell_last_update_ms[seg][cell]);
                if(age_ms <= timeout_ms)
                {
                    cell_mask |= bit;
                }
            }
        }

        for(uint8_t sensor = 0u; sensor < NTEMPS; sensor++)
        {
            uint32_t bit = (uint32_t)(1UL << sensor);
            if((dev->hil_temp_seen_mask[seg] & bit) != 0u)
            {
                uint32_t age_ms = (uint32_t)(now_ms - dev->hil_temp_last_update_ms[seg][sensor]);
                if(age_ms <= timeout_ms)
                {
                    temp_mask |= bit;
                }
            }
        }

        dev->smb.last_cell_updated_mask[seg] = cell_mask;
        dev->smb.last_cell_pec_mask[seg] = 0u;
        dev->smb.last_temp_updated_mask[seg] = temp_mask;
    }
}

void accumulator_update_voltage_stats(accumulator_t *dev)
{
    accumulator_update_voltage_stats_at(dev, 0u);
}


void accumulator_update_temp_stats(accumulator_t *dev)
{
    /* Capture producers and the acquisition task use the RTOS tick epoch.
     * Zero is a valid acquisition time, never a substitute for current time. */
    accumulator_update_temp_stats_at(dev, osKernelGetTickCount());
}
