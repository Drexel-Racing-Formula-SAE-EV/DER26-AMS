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
       (dev->smb.hspi == NULL) ||
       (dev->smb.htim == NULL) ||
       (dev->smb.cs_port[STRING_A] == NULL) ||
       (dev->smb.cs_port[STRING_B] == NULL) ||
       (dev->smb.cs_pin[STRING_A] == 0u) ||
       (dev->smb.cs_pin[STRING_B] == 0u))
    {
        return false;
    }

#if AMS_ENABLE_APM_2950 && !AMS_HIL_REPLACE_ADBMS
    if((dev->apm.num_ics != NAPMS) ||
       (dev->apm.ics_capacity != NAPMS) ||
       (dev->apm.ics != dev->apm_ics) ||
       (dev->apm.string != STRING_B) ||
       (dev->apm.write_string != STRING_B) ||
       (dev->apm.hspi != dev->smb.hspi) ||
       (dev->apm.htim != dev->smb.htim) ||
       (dev->apm.cs_port[STRING_A] != dev->smb.cs_port[STRING_A]) ||
       (dev->apm.cs_port[STRING_B] != dev->smb.cs_port[STRING_B]) ||
       (dev->apm.cs_pin[STRING_A] != dev->smb.cs_pin[STRING_A]) ||
       (dev->apm.cs_pin[STRING_B] != dev->smb.cs_pin[STRING_B]))
    {
        return false;
    }
#endif

    return true;
}

int smb_read_voltage(adbms6830_driver_t* dev);
static int smb_read_voltage_checked(adbms6830_driver_t *dev,
                                    bool *compatible_adi1_sent);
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

/* After adBms6830_init(): read back the configuration, require a clean
 * diagnostic baseline and run the start-up self-test. */
static void accumulator_smb_bring_up(accumulator_t *dev)
{
	if((dev->smb_init_status == HAL_OK) &&
	   !adbms6830_set_monitored_cell_count(&dev->smb, NCELLS))
	{
		dev->smb_init_status = HAL_ERROR;
	}
	if(dev->smb_init_status == HAL_OK)
	{
		const adbms6830_diag_health_t *health;
		HAL_StatusTypeDef baseline_status;

		/* A successful write only proves that the MCU completed the SPI
		 * transfer. Read both configuration groups back, clear power-on flags,
		 * then require a fresh clean Status A-E image before declaring the
		 * monitor chain ready for safety use. */
		adbms_spi_lock();
		dev->smb_init_status = adbms6830_verify_config_readback(&dev->smb);
		health = adbms6830_diag_health_get(&dev->smb);
		if((dev->smb_init_status == HAL_OK) &&
		   ((health == NULL) || (health->config_mismatch_mask != 0u)))
		{
			dev->smb_init_status = HAL_ERROR;
		}
		if(dev->smb_init_status == HAL_OK)
		{
			baseline_status = adbms6830_establish_diagnostic_baseline(&dev->smb);
#if AMS_ENABLE_ADBMS_STARTUP_POST
            if(baseline_status == HAL_OK)
            {
                baseline_status = adbms6830_run_startup_post(&dev->smb);
            }
#endif
			health = adbms6830_diag_health_get(&dev->smb);

			/* Keep the legacy safety-ready result strict, but preserve a separate
			 * read-only transport capability when the only blocking class is the
			 * reported C-vs-S comparison.  Identity/configuration integrity and all
			 * non-CS status/reference classes must still be clean. */
			dev->smb_transport_ready = dev->delay_timer_ready &&
#if AMS_ENABLE_ADBMS_STARTUP_POST
                dev->smb.post.passed &&
#endif
				adbms6830_diagnostic_transport_ok(&dev->smb) &&
				adbms6830_non_cs_diagnostics_ok(&dev->smb) &&
				(health != NULL) &&
				(health->config_mismatch_mask == 0u);
			dev->smb_init_status = baseline_status;
		}
		adbms_spi_unlock();
	}
	dev->smb_ready = (dev->smb_init_status == HAL_OK);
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
#if AMS_ENABLE_APM_2950 || AMS_HIL_REPLACE_ADBMS || AMS_APM_STANDALONE_EVAL_BENCH
    (void)dev; (void)wait_fn; (void)time_fn; (void)ctx;
    return false;
#else
    if((dev == NULL) || (dev->smb.hspi == NULL) || !dev->delay_timer_ready)
    {
        return false;
    }

    SPI_HandleTypeDef *const hspi = dev->smb.hspi;
    TIM_HandleTypeDef *const htim = dev->smb.htim;
    GPIO_TypeDef *const port_a = dev->smb.cs_port[0], *const port_b = dev->smb.cs_port[1];
    const uint16_t pin_a = dev->smb.cs_pin[0], pin_b = dev->smb.cs_pin[1];

    adbms_spi_lock();
    dev->smb_transport_ready = false;
    dev->smb_ready = false;
    dev->last_balance_durable_zero_verified = false;
    memset(dev->smb_ics, 0, sizeof(dev->smb_ics));
    dev->smb_init_status = adBms6830_init(&dev->smb, NSMBS,
        (uint8_t)ACCUMULATOR_PHYSICAL_CHAIN_COUNT, dev->smb_ics, NSMBS, hspi,
        port_a, port_b, pin_a, pin_b, ACCUMULATOR_SMB_STRING, htim);
    adbms6830_bind_runtime_hooks(&dev->smb, wait_fn, time_fn, ctx);
    accumulator_smb_bring_up(dev);
    if(dev->smb_transport_ready &&
       (!accumulator_final_ring_topology_valid(dev) ||
        (accumulator_emergency_balance_inhibit(dev, ACCUMULATOR_BALANCE_INHIBIT_CONFIG) != 0)))
    {
        dev->smb_transport_ready = false;
        dev->smb_ready = false;
        dev->smb_init_status = HAL_ERROR;
    }
    adbms_spi_unlock();
    return dev->smb_transport_ready;
#endif
}

bool accumulator_rewrite_chip_settings(accumulator_t *dev, uint8_t ic)
{
    adbms6830_driver_t *const smb = &dev->smb;

    adbms_spi_lock();
    adbms6830_link_forget(smb);     /* its reference is off */
    smb->filtered_voltage_ready = false;
    smb->filtered_successful_epoch_count = 0u;
    const bool ok = (adbms6830_wrcfga_checked(smb) == HAL_OK) &&
        (accumulator_emergency_balance_inhibit(dev, ACCUMULATOR_BALANCE_INHIBIT_CONFIG) == 0) &&
        (adbms6830_clear_chip_flags(smb, ic) == HAL_OK) &&
        (adbms6830_verify_config_readback(smb) == HAL_OK);
    adbms_spi_unlock();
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
	dev->smb_init_status = HAL_ERROR;
	dev->apm_ready = false;
	dev->apm_init_status = HAL_ERROR;
	dev->apm_full_ring_awake_token = false;
    dev->last_balance_mute_ok = false;
    dev->last_balance_durable_zero_verified = false;
    dev->last_balance_unmute_ok = false;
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
	dev->smb_init_status = HAL_ERROR;
	dev->smb_transport_ready = false;
	dev->smb_ready = false;
#else
	/* Temporary low-voltage chain: one SMB reached through the ADBMS6822
	 * evaluation board on String B / CS_B.  No APM is present. */
	memset(dev->smb_ics, 0, sizeof(dev->smb_ics));
	dev->smb_init_status = adBms6830_init(&dev->smb,
	                                      NSMBS,
	                                      (uint8_t)ACCUMULATOR_PHYSICAL_CHAIN_COUNT,
	                                      dev->smb_ics,
	                                      NSMBS,
	                                      hspi,
	                                      cs_port_a,
	                                      cs_port_b,
	                                      cs_pin_a,
	                                      cs_pin_b,
                                              ACCUMULATOR_SMB_STRING,
	                                      ready_timer);
	accumulator_smb_bring_up(dev);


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
		adbms6830_resync_command_counter_tracking(&dev->smb);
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
            dev->smb_init_status = HAL_ERROR;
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
	status = smb_read_voltage_checked(&dev->smb, &compatible_adi1_sent);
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
		adbms6830_note_external_counter_increments(
			&dev->smb,
			ADBMS2950_SHARED_COUNTER_INCREMENTS_PER_SAMPLE);
	}
	else
	{
		adbms6830_resync_command_counter_tracking(&dev->smb);
	}
	adbms_spi_unlock();
#endif
	return (status == HAL_OK) ? 0 : -1;
}

int smb_read_voltage(adbms6830_driver_t* dev)
{
	return smb_read_voltage_checked(dev, NULL);
}

static int smb_read_voltage_checked(adbms6830_driver_t *dev,
                                    bool *compatible_adi1_sent)
{
#if AMS_ENABLE_PERIODIC_S_DIAGNOSTIC && AMS_S_PATH_ECO_VALIDATED
    bool continuous_c_was_running = false;
#endif
    if(compatible_adi1_sent != NULL)
    {
        *compatible_adi1_sent = false;
    }

    if(dev == NULL)
    {
        return -1;
    }

    memset(dev->last_cell_updated_mask, 0, sizeof(dev->last_cell_updated_mask));
    memset(dev->last_cell_pec_mask, 0, sizeof(dev->last_cell_pec_mask));

    if((dev->ics == NULL) || (dev->num_ics <= 0) ||
       (dev->num_ics > (int)dev->ics_capacity) ||
       (dev->num_ics > (int)ADBMS6830_MAX_TRACKED_ICS))
    {
        return -1;
    }

#if AMS_ENABLE_PERIODIC_S_DIAGNOSTIC && AMS_S_PATH_ECO_VALIDATED
    continuous_c_was_running = dev->continuous_c_running;
    if(!continuous_c_was_running)
#endif
    {
        /* REFON maturity is verified once, then retained only with fresh,
         * integrity-checked chain traffic. No per-scan reference/wake delay. */
        if(adbms6830_prepare_reference(dev) != HAL_OK) return -1;
    }

	// 2. START ADC CONVERSION
	if(adbms6830_start_adc_cell_voltage_measurement(dev) != HAL_OK)
	{
		return -1;
	}
	if(compatible_adi1_sent != NULL)
	{
#if AMS_ENABLE_PERIODIC_S_DIAGNOSTIC && AMS_S_PATH_ECO_VALIDATED
		/* Only the first/recovery ADCV is physically emitted once continuous C
		 * is established. This also stops resetting an already-continuous
		 * ADBMS2950 current-conversion epoch on every cell read. */
		*compatible_adi1_sent = !continuous_c_was_running;
#else
		*compatible_adi1_sent = true;
#endif
	}

#if AMS_ENABLE_PERIODIC_S_DIAGNOSTIC && AMS_S_PATH_ECO_VALIDATED
	if(!continuous_c_was_running)
	{
		/* C provides 1 ms results and AVG8 needs one complete 8 ms window. */
		if(adbms6830_wait_cooperative(dev, 9000u) != HAL_OK)
		{
			return -1;
		}
	}
#else
#if AMS_VOLTAGE_MODE == AMS_VOLTAGE_MODE_C_ONLY_MVP
    /* RD_OFF C results are available every millisecond; retain a complete
     * 8 ms window for the optionally requested AVG8 product plus margin. */
    if(adbms6830_wait_cooperative(dev,9000u)!=HAL_OK) return -1;
#else
	/* Current Rev5 uses the redundant C/S command. Depending on C-ADC
	 * synchronization the documented result time is 8 ms to 16 ms. */
	if(adbms6830_wait_cooperative(dev,
	                               ADBMS6830_REDUNDANT_CONVERSION_WAIT_US) != HAL_OK)
	{
		return -1;
	}
#endif

#endif
	// 4. SNAP, READ, AND PARSE
    bool optional_due = true;
#if AMS_ESTIMATOR_VOLTAGE_SOURCE == AMS_ESTIMATOR_VOLTAGE_SOURCE_RAW
    optional_due = (dev->session.optional_voltage_epoch++ % AMS_ADBMS_OPTIONAL_PRODUCT_DIVISOR) == 0u;
#endif
	if(adbms6830_read_cell_voltage_products(
           dev,
           optional_due && (AMS_ENABLE_ADBMS_AVG8_VOLTAGE != 0),
           optional_due && (AMS_ENABLE_ADBMS_FILTERED_VOLTAGE != 0)) != HAL_OK)
	{
		return -1;
	}
//	adbms6830_wakeup(dev);
	return 0;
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
    local.diagnostic_status = HAL_ERROR;
    local.restore_status = HAL_ERROR;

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
    local.diagnostic_status = adbms6830_run_open_wire_diagnostic_path(
        &dev->smb,
        ADBMS6830_OPEN_WIRE_PATH_C);

    health = adbms6830_diag_health_get(&dev->smb);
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
    restore_result = smb_read_voltage_checked(&dev->smb,
                                               &compatible_adi1_sent);
    local.restore_status = (restore_result == 0) ? HAL_OK : HAL_ERROR;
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

    return ((local.diagnostic_status == HAL_OK) &&
            local.complete &&
            (local.fault_ic_mask == 0u) &&
            local.restored_normal_c_image) ? 0 : -1;
}

#define ACCUMULATOR_TEMP_MUX_SETTLE_US 3000u
#if AMS_TEMP_PULLUPS_TARGET_VALIDATED
#define ACCUMULATOR_TEMP_TRANSACTION_ATTEMPTS 2u
#else
/* Rev5 100-ohm pull-ups are not electrically validated. Explicit bench
 * commands make one bounded attempt only; automatic scanning is build-gated. */
#define ACCUMULATOR_TEMP_TRANSACTION_ATTEMPTS 1u
#endif

static int accumulator_temp_select_checked(adbms6830_driver_t *dev,
                                           uint8_t sensor)
{
    for(uint8_t attempt = 0u;
        attempt < ACCUMULATOR_TEMP_TRANSACTION_ATTEMPTS;
        attempt++)
    {
        if(mux_set_channel(dev, sensor) == 0)
        {
            /* The caller waits once after the final mux selection. Every
             * selected analog node then gets at least the original 3 ms. */
            return 0;
        }
        if((attempt + 1u) < ACCUMULATOR_TEMP_TRANSACTION_ATTEMPTS)
        {
            if(adbms6830_wait_cooperative(dev,
                                   ACCUMULATOR_TEMP_MUX_SETTLE_US) != HAL_OK)
            {
                return -1;
            }
        }
    }
    return -1;
}

static int accumulator_temp_capture_checked(adbms6830_driver_t *dev,
                                            uint8_t sensor)
{
    for(uint8_t attempt = 0u;
        attempt < ACCUMULATOR_TEMP_TRANSACTION_ATTEMPTS;
        attempt++)
    {
        if(mux_read_gpio_voltage(dev, sensor) == 0)
        {
            /* Conversion is complete before the checked read. There is no
             * silicon requirement for an extra millisecond after readback. */
            return 0;
        }
        if((attempt + 1u) < ACCUMULATOR_TEMP_TRANSACTION_ATTEMPTS)
        {
            if(adbms6830_wait_cooperative(dev,
                                   ACCUMULATOR_TEMP_MUX_SETTLE_US) != HAL_OK)
            {
                return -1;
            }
        }
    }
    return -1;
}

int smb_prepare_temp(adbms6830_driver_t* dev)
{
    uint8_t selected[ADBMS6830_MUX_COUNT];

    if(dev == NULL)
    {
        return -1;
    }

    dev->temp_prepare_attempted=true;
    dev->temp_prepare_ok=false;
    dev->temp_visit_generation++;
    memset(dev->temp_select_last_ms, 0, sizeof(dev->temp_select_last_ms));
    memset(dev->temp_capture_last_ms, 0, sizeof(dev->temp_capture_last_ms));
    dev->temp_settle_last_ms = 0u;

    for(uint8_t ic = 0u; ic < ADBMS6830_MAX_TRACKED_ICS; ic++)
    {
        dev->last_temp_updated_mask[ic] = 0u;
        dev->temp_scheduled_mask[ic] = 0u;
        dev->temp_attempted_mask[ic] = 0u;
    }

    if((dev->ics == NULL) || (dev->num_ics <= 0) ||
       (dev->num_ics > (int)dev->ics_capacity) ||
       (dev->num_ics > (int)ADBMS6830_MAX_TRACKED_ICS))
    {
        return -1;
    }

    if(adbms6830_wakeup_checked(dev) != HAL_OK)
    {
        return -1;
    }

    /* All three muxes select the same local channel first, settle, and are
     * then captured one at a time. This avoids publishing a sample whose mux
     * address/ACK did not belong to that exact sensor. */
    if(!dev->temp_repeat_visit || (sensor_num == 0u))
    {
        sensor_num = (sensor_num % (NTEMPS / ADBMS6830_MUX_COUNT)) + 1u;
    }
    dev->temp_repeat_visit = false;
    selected[0] = (uint8_t)(sensor_num - 1u);
    selected[1] = (uint8_t)(sensor_num + 7u);
    selected[2] = (uint8_t)(sensor_num + 15u);

    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        for(uint8_t mux = 0u; mux < ADBMS6830_MUX_COUNT; mux++)
        {
            dev->temp_scheduled_mask[ic] |= 1UL << selected[mux];
        }
    }

    for(uint8_t mux = 0u; mux < ADBMS6830_MUX_COUNT; mux++)
    {
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            dev->temp_attempted_mask[ic] |= 1UL << selected[mux];
        }
        uint32_t phase_start = osKernelGetTickCount();
        int phase_status = accumulator_temp_select_checked(dev, selected[mux]);
        dev->temp_select_last_ms[mux] = osKernelGetTickCount() - phase_start;
        if(phase_status != 0)
        {
            return -1;
        }
    }

    memcpy(dev->temp_prepared_sensors,selected,sizeof(selected));
    dev->temp_prepared_integrity_epoch=dev->diagnostic_integrity_epoch;
    dev->temp_prepared_tick=HAL_GetTick();
    dev->temp_prepared_us=dev->time_us_fn ? dev->time_us_fn(dev->runtime_hook_ctx) : HAL_GetTick()*1000u;
    dev->temp_prepare_ok=true;
    return 0;
}

int smb_read_temp(adbms6830_driver_t *dev)
{
    if(!dev) return -1;
    if(!dev->temp_prepare_attempted) (void)smb_prepare_temp(dev);
    dev->temp_prepare_attempted=false; /* consume once, including failures */
    bool prepared_ok=dev->temp_prepare_ok;
    dev->temp_prepare_ok=false;
    if(!prepared_ok || (uint32_t)(HAL_GetTick()-dev->temp_prepared_tick)>200u ||
       dev->diagnostic_integrity_epoch!=dev->temp_prepared_integrity_epoch ||
       !dev->ics || dev->num_ics<=0 || dev->num_ics>(int)ADBMS6830_MAX_TRACKED_ICS ||
       dev->num_ics>dev->ics_capacity) return -1;
    uint8_t selected[ADBMS6830_MUX_COUNT];
    memcpy(selected,dev->temp_prepared_sensors,sizeof(selected));
    uint16_t expected=(uint16_t)((1u<<(uint8_t)dev->num_ics)-1u);
    for(uint8_t mux=0;mux<ADBMS6830_MUX_COUNT;mux++) {
        if((dev->mux_selection_valid_mask[mux] & expected)!=expected) return -1;
        for(uint8_t ic=0;ic<(uint8_t)dev->num_ics;ic++)
            if(dev->mux_selected_channel[ic][mux] != selected[mux]%(NTEMPS / ADBMS6830_MUX_COUNT)) return -1;
    }
    uint32_t now_us=dev->time_us_fn ? dev->time_us_fn(dev->runtime_hook_ctx) : HAL_GetTick()*1000u;
    uint32_t elapsed=now_us-dev->temp_prepared_us;
    /* A coarse-only clock may overstate elapsed by almost one millisecond. */
    uint32_t settle_required=ACCUMULATOR_TEMP_MUX_SETTLE_US+(dev->time_us_fn ? 0u : 1000u);
    uint32_t remaining=elapsed<settle_required ? settle_required-elapsed : 0u;
    dev->temp_settle_saved_us=elapsed<ACCUMULATOR_TEMP_MUX_SETTLE_US ? elapsed : ACCUMULATOR_TEMP_MUX_SETTLE_US;
    uint32_t settle_start = osKernelGetTickCount();
    HAL_StatusTypeDef settle_status = remaining ? adbms6830_wait_cooperative(dev, remaining) : HAL_OK;
    dev->temp_settle_last_ms = osKernelGetTickCount() - settle_start;
    if(settle_status != HAL_OK)
    {
        return -1;
    }

    for(uint8_t mux = 0u; mux < ADBMS6830_MUX_COUNT; mux++)
    {
        uint32_t phase_start = osKernelGetTickCount();
        int phase_status = accumulator_temp_capture_checked(dev, selected[mux]);
        dev->temp_capture_last_ms[mux] = osKernelGetTickCount() - phase_start;
        if(phase_status != 0)
        {
            return -1;
        }
    }

    return 0;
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

int accumulator_set_temp_ch(accumulator_t *dev, uint8_t channel)
{
    if(dev == NULL)
    {
        return -1;
    }

    return accumulator_set_mux_ch(dev, channel, 0u);
}

int accumulator_set_mux_ch(accumulator_t *dev, uint8_t channel, uint8_t addr7)
{
	int status;

	(void)addr7;

	if((dev == NULL) || !dev->smb_transport_ready ||
	   !accumulator_final_ring_topology_valid(dev) ||
	   (channel >= NTEMPS))
	{
		return -1;
	}

	adbms_spi_lock();
	status = mux_set_channel(&dev->smb, channel);
	adbms_spi_unlock();
	return status;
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
