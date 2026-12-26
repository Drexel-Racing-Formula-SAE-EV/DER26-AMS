/*
 * cell_monitor.c
 * Author: Mahad Faisal* (2026)
 *
 * The calls of cell_monitor.h: which commands go to the chips, in which order. The commands
 * themselves are in adbms6830_*.c.
 */
#include <string.h>
#include "drivers/cell_monitor/cell_monitor.h"
#include "drivers/cell_monitor/adbms6830_functions.h"
#include "drivers/cell_monitor/adbms6830_internal.h"

#define THERMISTOR_SETTLE_US 3000u
#define MUX_POSITIONS (ADBMS6830_TEMP_SENSOR_COUNT / ADBMS6830_MUX_COUNT)

static bool chain_valid(const adbms6830_driver_t *dev)
{
    return (dev->ics != NULL) && (dev->num_ics > 0) &&
           (dev->num_ics <= (int)dev->ics_capacity) &&
           (dev->num_ics <= (int)ADBMS6830_MAX_TRACKED_ICS);
}

/* ------------------------------------------------------------------ start */

void cell_set_waits(adbms6830_driver_t *dev, const cell_waits_t *waits)
{
    adbms6830_bind_runtime_hooks(dev, waits->wait_us, waits->now_us, waits->context);
}

cell_result_t cell_start(adbms6830_driver_t *dev, const cell_config_t *config,
                         adbms6830_asic *chips, uint8_t room,
                         const cell_port_t *port, void *board, const cell_waits_t *waits,
                         bool *usable)
{
    if(usable != NULL)
    {
        *usable = false;
    }
    cell_result_t result = adBms6830_init(dev, config, chips, room, port, board);
    if(waits != NULL)
    {
        cell_set_waits(dev, waits);
    }
    if(result != CELL_OK)
    {
        return result;
    }

    /* A successful write only proves that the MCU completed the SPI
     * transfer. Read both configuration groups back, clear power-on flags,
     * then require a fresh clean Status A-E image before declaring the
     * monitor chain ready for safety use. */
    cell_lock(dev);
    result = adbms6830_verify_config_readback(dev);
    if((result == CELL_OK) && (dev->health.config_mismatch_mask != 0u))
    {
        result = CELL_ERROR;
    }
    if(result == CELL_OK)
    {
        result = adbms6830_establish_diagnostic_baseline(dev);
        if((result == CELL_OK) && dev->config.power_on_test)
        {
            result = adbms6830_run_startup_post(dev);
        }
        /* The result stays strict, but *usable is also true when the only blocking class is
         * the reported C-vs-S comparison.  Identity/configuration integrity and all non-CS
         * status/reference classes must still be clean. */
        if(usable != NULL)
        {
            *usable = (!dev->config.power_on_test || dev->post.passed) &&
                      adbms6830_diagnostic_transport_ok(dev) &&
                      adbms6830_non_cs_diagnostics_ok(dev) &&
                      (dev->health.config_mismatch_mask == 0u);
        }
    }
    cell_unlock(dev);
    return result;
}

cell_result_t cell_wait_us(adbms6830_driver_t *dev, uint16_t us)
{
    return adbms6830_us_delay(dev, us);
}

/* ------------------------------------------------------------------ read */

cell_result_t cell_read_cells(adbms6830_driver_t *dev, bool *started)
{
    if(started != NULL)
    {
        *started = false;
    }
    if(dev == NULL)
    {
        return CELL_ERROR;
    }

    memset(dev->last_cell_updated_mask, 0, sizeof(dev->last_cell_updated_mask));
    memset(dev->last_cell_pec_mask, 0, sizeof(dev->last_cell_pec_mask));
    if(!chain_valid(dev))
    {
        return CELL_ERROR;
    }

    const cell_config_t *const config = &dev->config;
    const bool running = config->measure_all_the_time && dev->continuous_c_running;
    if(!running)
    {
        /* REFON maturity is verified once, then retained only with fresh,
         * integrity-checked chain traffic. No per-scan reference/wake delay. */
        const cell_result_t ready = adbms6830_prepare_reference(dev);
        if(ready != CELL_OK) return ready;
    }

    cell_result_t result = adbms6830_start_adc_cell_voltage_measurement(dev);
    if(result != CELL_OK)
    {
        return result;
    }
    if(started != NULL)
    {
        /* Only the first/recovery ADCV is physically emitted once continuous C
         * is established. This also stops resetting an already-continuous
         * ADBMS2950 current-conversion epoch on every cell read. */
        *started = !running;
    }

    /* C provides 1 ms results and AVG8 needs one complete 8 ms window: 9 ms. The
     * redundant C/S command takes 8 ms to 16 ms, depending on the C-ADC. */
    const bool c_only = config->measure_all_the_time || !config->compare_converters;
    if(!running)
    {
        result = adbms6830_wait_cooperative(dev, c_only ? 9000u : ADBMS6830_REDUNDANT_CONVERSION_WAIT_US);
        if(result != CELL_OK) return result;
    }

    const bool averages = (config->averages_every <= 1u) ||
        ((dev->session.optional_voltage_epoch++ % config->averages_every) == 0u);
    return adbms6830_read_cell_voltage_products(dev, averages && config->read_average,
                                                averages && config->read_filtered);
}

static cell_result_t select_one(adbms6830_driver_t *dev, uint8_t sensor)
{
    for(uint8_t attempt = 1u; ; attempt++)
    {
        /* The caller waits once after the final mux selection. Every
         * selected analog node then gets at least the original 3 ms. */
        if(mux_set_channel(dev, sensor) == 0) return CELL_OK;
        if(attempt >= dev->config.mux_tries) return CELL_ERROR;
        const cell_result_t result = adbms6830_wait_cooperative(dev, THERMISTOR_SETTLE_US);
        if(result != CELL_OK) return result;
    }
}

static cell_result_t read_one(adbms6830_driver_t *dev, uint8_t sensor)
{
    for(uint8_t attempt = 1u; ; attempt++)
    {
        /* Conversion is complete before the checked read. There is no
         * silicon requirement for an extra millisecond after readback. */
        if(mux_read_gpio_voltage(dev, sensor) == 0) return CELL_OK;
        if(attempt >= dev->config.mux_tries) return CELL_ERROR;
        const cell_result_t result = adbms6830_wait_cooperative(dev, THERMISTOR_SETTLE_US);
        if(result != CELL_OK) return result;
    }
}

cell_result_t cell_select_thermistors(adbms6830_driver_t *dev, uint8_t position)
{
    uint8_t selected[ADBMS6830_MUX_COUNT];

    if(dev == NULL)
    {
        return CELL_ERROR;
    }

    dev->temp_prepare_attempted = true;
    dev->temp_prepare_ok = false;
    dev->temp_visit_generation++;
    memset(dev->temp_select_last_ms, 0, sizeof(dev->temp_select_last_ms));
    memset(dev->temp_capture_last_ms, 0, sizeof(dev->temp_capture_last_ms));
    dev->temp_settle_last_ms = 0u;
    memset(dev->last_temp_updated_mask, 0, sizeof(dev->last_temp_updated_mask));
    memset(dev->temp_scheduled_mask, 0, sizeof(dev->temp_scheduled_mask));
    memset(dev->temp_attempted_mask, 0, sizeof(dev->temp_attempted_mask));

    if(!chain_valid(dev) || (position >= MUX_POSITIONS))
    {
        return CELL_ERROR;
    }
    cell_result_t result = adbms6830_wakeup_checked(dev);
    if(result != CELL_OK)
    {
        return result;
    }

    /* All three muxes select the same local channel first, settle, and are
     * then captured one at a time. This avoids publishing a sample whose mux
     * address/ACK did not belong to that exact sensor. */
    for(uint8_t mux = 0u; mux < ADBMS6830_MUX_COUNT; mux++)
    {
        selected[mux] = (uint8_t)(position + mux * MUX_POSITIONS);
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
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
        const uint32_t from = dev->port->stamp_ms(dev->board);
        result = select_one(dev, selected[mux]);
        dev->temp_select_last_ms[mux] = dev->port->stamp_ms(dev->board) - from;
        if(result != CELL_OK)
        {
            return result;
        }
    }

    memcpy(dev->temp_prepared_sensors, selected, sizeof(selected));
    dev->temp_prepared_integrity_epoch = dev->diagnostic_integrity_epoch;
    dev->temp_prepared_tick = cell_now_ms(dev);
    dev->temp_prepared_us = adbms6830_runtime_time_us(dev);
    dev->temp_prepare_ok = true;
    return CELL_OK;
}

cell_result_t cell_read_thermistors(adbms6830_driver_t *dev)
{
    uint8_t selected[ADBMS6830_MUX_COUNT];

    if(dev == NULL)
    {
        return CELL_ERROR;
    }
    const bool selected_ok = dev->temp_prepare_ok;
    dev->temp_prepare_attempted = false;      /* consume once, including failures */
    dev->temp_prepare_ok = false;
    if(!selected_ok || ((uint32_t)(cell_now_ms(dev) - dev->temp_prepared_tick) > 200u) ||
       (dev->diagnostic_integrity_epoch != dev->temp_prepared_integrity_epoch) ||
       !chain_valid(dev))
    {
        return CELL_ERROR;
    }
    memcpy(selected, dev->temp_prepared_sensors, sizeof(selected));
    const uint16_t expected = (uint16_t)((1u << (uint8_t)dev->num_ics) - 1u);
    for(uint8_t mux = 0u; mux < ADBMS6830_MUX_COUNT; mux++)
    {
        if((dev->mux_selection_valid_mask[mux] & expected) != expected) return CELL_ERROR;
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            if(dev->mux_selected_channel[ic][mux] != (selected[mux] % MUX_POSITIONS)) return CELL_ERROR;
        }
    }

    const uint32_t elapsed = adbms6830_runtime_time_us(dev) - dev->temp_prepared_us;
    /* A coarse-only clock may overstate elapsed by almost one millisecond. */
    const uint32_t settle = THERMISTOR_SETTLE_US + ((dev->time_us_fn != NULL) ? 0u : 1000u);
    dev->temp_settle_saved_us = (elapsed < THERMISTOR_SETTLE_US) ? elapsed : THERMISTOR_SETTLE_US;
    const uint32_t settle_from = dev->port->stamp_ms(dev->board);
    cell_result_t result = (elapsed < settle) ?
        adbms6830_wait_cooperative(dev, settle - elapsed) : CELL_OK;
    dev->temp_settle_last_ms = dev->port->stamp_ms(dev->board) - settle_from;

    for(uint8_t mux = 0u; (mux < ADBMS6830_MUX_COUNT) && (result == CELL_OK); mux++)
    {
        const uint32_t from = dev->port->stamp_ms(dev->board);
        result = read_one(dev, selected[mux]);
        dev->temp_capture_last_ms[mux] = dev->port->stamp_ms(dev->board) - from;
    }
    return result;
}

/* -------------------------------------------------------------- balancing */

/* Balancing owns only DCC/PWM.  The ADBMS6830 discharge timer is a separate feature and
 * must never be armed implicitly by a clear/apply helper. */
static void clear_switches(adbms6830_driver_t *dev)
{
    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        adbms6830_asic *const chip = &dev->ics[ic];
        chip->tx_cfgb.dcc = 0u;
        memset(chip->PwmA.pwma, 0, sizeof(chip->PwmA.pwma));
        memset(chip->PwmB.pwmb, 0, sizeof(chip->PwmB.pwmb));
    }
}

/* This is intentionally best-effort: the original write/readback error remains the reported
 * result, but every failed balance transaction still gets an immediate second attempt to
 * command all discharge paths off. */
static void try_all_off(adbms6830_driver_t *dev)
{
    clear_switches(dev);
    adbms6830_disable_discharge_timer_shadow(dev);
    (void)adbms6830_wrcfgb_checked_reason(dev, ADBMS6830_CFGB_WRITE_BALANCE_RECOVERY);
    (void)adbms6830_write_pwm_checked(dev);
}

static cell_result_t write_switches(adbms6830_driver_t *dev, adbms6830_cfgb_write_reason_t reason,
                                    bool always_write_pwm)
{
    cell_result_t result = adbms6830_wrcfgb_checked_reason(dev, reason);
    if((result == CELL_OK) || always_write_pwm)
    {
        const cell_result_t pwm = adbms6830_write_pwm_checked(dev);
        if(result == CELL_OK) result = pwm;
    }
    return (result == CELL_OK) ? adbms6830_verify_balance_readback(dev) : result;
}

cell_result_t cell_set_balancing(adbms6830_driver_t *dev, const uint16_t cells[], uint8_t duty,
                                 cell_balance_t *state)
{
    *state = (cell_balance_t){0};
    if(!adbms6830_topology_valid(dev) || (cells == NULL))
    {
        return CELL_ERROR;
    }
    cell_lock(dev);

    /* Program a new balance plan only while discharge is muted.  This avoids
     * exposing a partially written CFGB/PWM image on the physical switches. */
    cell_result_t result = adbms6830_mute_checked(dev);
    state->muted = (result == CELL_OK);
    if(result == CELL_OK)
    {
        /* This does not touch the separate discharge-timer policy. */
        clear_switches(dev);
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            for(uint8_t cell = 0u; cell < dev->config.cells_per_chip; cell++)
            {
                uint8_t *const pwm = (cell < PWMA) ? &dev->ics[ic].PwmA.pwma[cell] :
                                                     &dev->ics[ic].PwmB.pwmb[cell - PWMA];
                if((cells[ic] & (uint16_t)(1u << cell)) != 0u) *pwm = duty & 0x0Fu;
            }
        }
        /* Only a completely written/read-back plan is eligible to become
         * physically active.  UNMUTE is deliberately the final bus action. */
        result = write_switches(dev, ADBMS6830_CFGB_WRITE_BALANCE_APPLY, false);
        if(result == CELL_OK) result = adbms6830_unmute_checked(dev);
        state->on = (result == CELL_OK);
    }

    if(result != CELL_OK)
    {
        /* Keep or re-establish the fast inhibit, then force the durable state
         * back to DCC/PWM zero.  Do not leave a latent nonzero plan underneath
         * MUTE after any failed apply/unmute transaction. */
        (void)adbms6830_mute_checked(dev);
        try_all_off(dev);
    }

    cell_unlock(dev);
    return result;
}

cell_result_t cell_stop_balancing(adbms6830_driver_t *dev, cell_balance_t *state)
{
    bool session_owned = false;

    *state = (cell_balance_t){0};
    if(!adbms6830_topology_valid(dev))
    {
        return CELL_ERROR;
    }
    cell_lock(dev);
    const bool previous_inhibit_in_progress = dev->balance_inhibit_in_progress;
    dev->balance_inhibit_in_progress = true;
    /* A newly queued fail-low request cannot cancel the fail-low transaction
     * already fulfilling it. Interrupts/tasks still run during all waits. */

    /* Failed session opening does not skip the checked safety actions. */
    (void)adbms6830_transaction_session_begin(dev, &session_owned);
    /* Stage 1: fastest ASIC-native discharge inhibit. */
    const cell_result_t mute = adbms6830_mute_checked(dev);
    state->muted = (mute == CELL_OK);

    /* Stage 2: make the safe state durable even if the ADBMS watchdog later
     * clears MUTE.  Clear every static/PWM request and disable the discharge
     * timer, then require physical-register readback. */
    adbms6830_disable_discharge_timer_shadow(dev);
    clear_switches(dev);
    const cell_result_t off = write_switches(dev, ADBMS6830_CFGB_WRITE_BALANCE_CLEAR, true);
    state->off_checked = (off == CELL_OK);
    if(off != CELL_OK)
    {
        try_all_off(dev);
    }

    adbms6830_transaction_session_end(dev, session_owned);
    dev->balance_inhibit_in_progress = previous_inhibit_in_progress;
    cell_unlock(dev);

    /* MUTE failure is still a failed emergency transition even when the slower
     * durable zero ultimately succeeds.  Callers retain both result bits. */
    return (mute != CELL_OK) ? mute : off;
}

cell_result_t cell_resume_balancing(adbms6830_driver_t *dev, cell_balance_t *state)
{
    state->on = false;
    cell_lock(dev);
    /* Never UNMUTE until the exact programmed DCC/PWM image has been read back successfully. */
    cell_result_t result = adbms6830_verify_balance_readback(dev);
    if(result == CELL_OK) result = adbms6830_unmute_checked(dev);
    state->on = (result == CELL_OK);
    cell_unlock(dev);
    return result;
}

/* ----------------------------------------------------------------- checks */

cell_result_t cell_self_test(adbms6830_driver_t *dev, cell_test_t test, uint8_t sensor)
{
    switch(test)
    {
        case CELL_TEST_CELL_WIRES: return adbms6830_run_open_wire_diagnostic_path(dev, ADBMS6830_OPEN_WIRE_PATH_C);
        case CELL_TEST_AUX: return adbms6830_run_aux2_redundancy(dev, sensor);
        case CELL_TEST_THERMISTOR_WIRE: return adbms6830_run_thermistor_open_wire(dev, sensor);
        case CELL_TEST_SECOND_CONVERTER: return adbms6830_run_s_periodic_diagnostic(dev);
        default: return CELL_ERROR;
    }
}

cell_result_t cell_self_test_step(adbms6830_driver_t *dev, uint8_t sensor, bool *complete)
{
    return adbms6830_thermistor_open_wire_step(dev, sensor, complete);
}

cell_result_t cell_start_status(adbms6830_driver_t *dev)
{
    return adbms6830_start_status_conversion(dev);
}

cell_result_t cell_finish_status(adbms6830_driver_t *dev)
{
    return adbms6830_complete_status_conversion(dev);
}

cell_result_t cell_check_settings(adbms6830_driver_t *dev)
{
    return adbms6830_verify_config_readback(dev);
}

cell_result_t cell_write_settings(adbms6830_driver_t *dev)
{
    return adbms6830_wrcfga_checked(dev);
}

cell_result_t cell_refresh_off(adbms6830_driver_t *dev)
{
    cell_result_t result = adbms6830_verify_balance_readback(dev);
    if(result == CELL_OK) result = adbms6830_wrcfgb_checked_reason(dev, ADBMS6830_CFGB_WRITE_BENCH_TIMER_REFRESH);
    if(result == CELL_OK) result = adbms6830_verify_config_readback(dev);
    return result;
}

/* ------------------------------------------------------- after a chip reset */

uint16_t cell_find_resets(adbms6830_driver_t *dev)
{
    return adbms6830_confirm_resets(dev);
}

cell_result_t cell_restore_chip(adbms6830_driver_t *dev, uint8_t chip, cell_balance_t *state)
{
    cell_lock(dev);
    adbms6830_link_forget(dev);     /* its reference is off */
    dev->filtered_voltage_ready = false;
    dev->filtered_successful_epoch_count = 0u;
    cell_result_t result = adbms6830_wrcfga_checked(dev);
    if(result == CELL_OK) result = cell_stop_balancing(dev, state);
    if(result == CELL_OK) result = adbms6830_clear_chip_flags(dev, chip);
    if(result == CELL_OK) result = adbms6830_verify_config_readback(dev);
    cell_unlock(dev);
    return result;
}

/* ----------------------------------------------------------------- health */

const adbms6830_diag_health_t *cell_health(const adbms6830_driver_t *dev)
{
    return adbms6830_diag_health_get(dev);
}

bool cell_status_complete(const adbms6830_driver_t *dev)
{
    return adbms6830_diagnostic_transport_ok(dev);
}

bool cell_status_good(const adbms6830_driver_t *dev)
{
    return adbms6830_non_cs_diagnostics_ok(dev);
}

uint32_t cell_settings_wanted(const adbms6830_driver_t *dev)
{
    return adbms6830_config_expected_fingerprint(dev);
}

uint32_t cell_settings_found(const adbms6830_driver_t *dev)
{
    return adbms6830_config_readback_fingerprint(dev);
}

void cell_scan_begin(adbms6830_driver_t *dev)
{
    adbms6830_session_begin_scan(dev);
}

void cell_scan_end(adbms6830_driver_t *dev)
{
    adbms6830_session_end_scan(dev);
}

void cell_note_commands(adbms6830_driver_t *dev, uint8_t count)
{
    adbms6830_note_external_counter_increments(dev, count);
}

void cell_forget_counters(adbms6830_driver_t *dev)
{
    adbms6830_resync_command_counter_tracking(dev);
}
