#include "config/ams_task_schedule.h"
#include "drivers/task_wait.h"
/*
 * estimator_task.c
 * Author: Mahad Faisal* (2026)
 *
 * Runs the P42A DADEKF estimator and the SoH/finite-horizon SoP pipeline at
 * 10 Hz. The estimator never directly drives BMS_OK, AIRs, charging, shutdown,
 * or balancing. In a vehicle build its heartbeat and fail-zero power contract
 * are nevertheless required before an external ECU may request torque.
 */

#include "app/tasks/estimator_task.h"

#include "logic/estimator/ams_soc_ekf.h"
#include "logic/estimator/ams_estimator_lut.h"
#include "logic/faults/ams_safety.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

void estimator_task_fn(void *argument);

#define ESTIMATOR_STACK_WORDS       AMS_STACK_ESTIMATOR_WORDS
#define ESTIMATOR_HIL_TIMEOUT_TICKS 500U
#define ESTIMATOR_HW_TIMEOUT_TICKS  500U
/* AMS_TEST_RELAXED keeps the last limit longer than the estimator its inputs. */
#define ESTIMATOR_LIMIT_KEEP_MS (AMS_TEST_RELAXED ? AMS_POWER_LIMIT_HOLD_MS : ESTIMATOR_HW_TIMEOUT_TICKS)
#define ESTIMATOR_HW_MIN_TEMP_C     (-40.0f)
#define ESTIMATOR_HW_MAX_TEMP_C     120.0f
#define ESTIMATOR_EPOCH_MIN_DT_MS    1U
#define ESTIMATOR_EPOCH_MAX_DT_MS    1000U

#if AMS_VEHICLE_60S
#define FUSE_CHECKPOINT_MAGIC 0x46555331u
#define FUSE_CHECKPOINT_IDLE_MS 2000u
#define FUSE_CHECKPOINT_CACHE_LINE 32u

/* Reserve an entire cache line so writeback cannot retain unrelated data. */
typedef struct
{
    uint32_t magic;
    uint32_t utilization_bits;
    uint32_t utilization_inverse;
    uint32_t flags;
    uint32_t flags_inverse;
    uint32_t reserved[3];
} fuse_checkpoint_t;

_Static_assert(sizeof(fuse_checkpoint_t) == FUSE_CHECKPOINT_CACHE_LINE,
               "Fuse checkpoint must occupy one cache line");
static volatile fuse_checkpoint_t fuse_checkpoint
    __attribute__((section(".noinit.fuse_checkpoint"),
                   aligned(FUSE_CHECKPOINT_CACHE_LINE)));

static void fuse_checkpoint_writeback(void)
{
    __DMB();
    SCB_CleanDCache_by_Addr((uint32_t *)(uintptr_t)&fuse_checkpoint,
                           sizeof(fuse_checkpoint));
    __DSB();
}

void estimator_invalidate_fuse_checkpoint(void)
{
    if(fuse_checkpoint.magic != 0u)
    {
        fuse_checkpoint.magic = 0u;
        fuse_checkpoint_writeback();
    }
}

static void estimator_restore_fuse_checkpoint(ams_power_state_t *power)
{
    const uint32_t reset = ams_safety_reset_flags();
    const uint32_t warm = RCC_CSR_SFTRSTF | RCC_CSR_PINRSTF;
    const uint32_t reject = RCC_CSR_PORRSTF | RCC_CSR_BORRSTF |
        RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF | RCC_CSR_LPWRRSTF;
    const uint32_t magic = fuse_checkpoint.magic;
    const uint32_t bits = fuse_checkpoint.utilization_bits;
    const uint32_t flags = fuse_checkpoint.flags;
    const bool intact = (bits == ~fuse_checkpoint.utilization_inverse) &&
                        (flags == ~fuse_checkpoint.flags_inverse);
    estimator_invalidate_fuse_checkpoint();

    float utilization;
    memcpy(&utilization, &bits, sizeof(utilization));
    if((reset & warm) == 0u || (reset & reject) != 0u ||
       magic != FUSE_CHECKPOINT_MAGIC || !intact || flags > 3u ||
       !isfinite(utilization) || utilization < 0.0f ||
       utilization > power->fuse_config.maximum_state_multiple ||
       (utilization >= 1.0f && (flags & 1u) == 0u) ||
       ((flags & 2u) != 0u && (flags & 1u) == 0u))
    {
        return;
    }

    /* Preserve the exhausted latch and take no cooling credit across reset. */
    power->fuse.thermal_utilization = utilization;
    power->fuse.thermal_state_initialized = 1u;
    power->fuse.budget_exhausted = (uint8_t)(flags & 1u);
    power->fuse.initial_state_conservative = (uint8_t)((flags >> 1) & 1u);
}

static void estimator_checkpoint_parked_fuse(const app_data_t *data,
                                             bool new_fuse_sample,
                                             uint32_t now)
{
    static uint32_t quiescent_since;
    static bool quiescent;
    const ams_power_state_t *power = &data->power_state;

    taskENTER_CRITICAL();
    const bool eligible = new_fuse_sample &&
        data->state == STATE_START && !data->bms_state &&
        !data->charger_output_enabled && !data->hard_fault &&
        power->fuse_result.authority_valid &&
        power->fuse_result.effective_current_a <=
            power->fuse_config.quiescent_current_a;

    if(!eligible)
    {
        quiescent = false;
    }
    else if(!quiescent)
    {
        quiescent_since = now;
        quiescent = true;
    }
    else if((now - quiescent_since) >= FUSE_CHECKPOINT_IDLE_MS)
    {
        uint32_t bits;
        memcpy(&bits, &power->fuse.thermal_utilization, sizeof(bits));
        const uint32_t flags = power->fuse.budget_exhausted |
            ((uint32_t)power->fuse.initial_state_conservative << 1);
        fuse_checkpoint.utilization_bits = bits;
        fuse_checkpoint.utilization_inverse = ~bits;
        fuse_checkpoint.flags = flags;
        fuse_checkpoint.flags_inverse = ~flags;
        fuse_checkpoint_writeback();
        fuse_checkpoint.magic = FUSE_CHECKPOINT_MAGIC;
        fuse_checkpoint_writeback();
    }
    taskEXIT_CRITICAL();
}
#endif

static StaticTask_t estimator_task_tcb;
static StackType_t estimator_task_stack[ESTIMATOR_STACK_WORDS];
static TaskHandle_t estimator_task_handle = NULL;

/* Separate advisory bank: no thermal-shadow output is fed back to EKF/SoP.
 * Existing publication age reconstructs the actual thermistor sample tick;
 * no driver access, bus ownership, conversions or wake activity is added. */
static void estimator_update_thermal_shadow(app_data_t *data,
    const ams_measurement_snapshot_t *m, uint32_t now)
{
    for(uint8_t seg=0u; seg<AMS_THERMAL_SEGMENTS; seg++)
    {
        ams_thermal_input_t input = {0};
        input.now_ms=now;
        input.source_ms=m ? m->voltage_complete_tick : now;
        /* No measured boundary exists in the current snapshot contract.
         * Explicit assumed bench boundary: always flagged, never authoritative. */
        input.boundary_c=25.0f;
        input.boundary_valid=true;
        input.boundary_assumed=true;
        if(m && seg<NSMBS)
        {
            input.surface_mask=m->temp_usable_mask[seg];
            for(uint8_t sensor=0u; sensor<NTEMPS && sensor<AMS_THERMAL_SENSORS; sensor++)
            {
                input.surface_c[sensor]=(float)m->temp_deci_c[seg][sensor]*0.1f;
                input.surface_tick[sensor]=m->publication_tick-m->temp_age_ms[seg][sensor];
            }
            input.current_valid=m->current.valid && m->current.sample_count>0u &&
                (m->validity_flags&AMS_MEAS_VALID_CURRENT)!=0u &&
                (uint32_t)(now-m->current.latest_sample_tick)<=100u &&
                (uint32_t)(input.source_ms-m->current.end_tick)<=100u &&
                (uint32_t)(m->current.end_tick-m->current.start_tick)<=1000u;
            input.current_calibrated=m->current.calibration_record_confident &&
                m->current.calibration_id!=0u;
            for(uint8_t i=0u;i<data->estimator.instance_count && i<AMS_EKF_MAX_INSTANCES;i++)
            {
                const ams_ekf_instance_t *e=&data->estimator.inst[i];
                /* No silent mapping from pack/split EKFs onto a full segment. */
                if(e->cfg.first_series_group!=(uint16_t)(seg*NCELLS) ||
                   e->cfg.series_group_count!=NCELLS) continue;
                if(!isfinite(e->soc) || e->soc<0.0f || e->soc>1.0f ||
                   !isfinite(e->t_core_C) || e->t_core_C<5.0f || e->t_core_C>40.0f)
                    break;
                float temp=e->t_core_C;
                float invr1=ams_p42a_inv_r1_from_luts(
                    ams_p42a_inv_c1(e->soc,temp),
                    ams_p42a_neg_inv_tau1(e->soc,temp));
                float parallel=e->cfg.parallel_cell_count;
                if(e->valid && e->model_domain_flags==0u &&
                   (uint32_t)(input.source_ms-e->last_voltage_tick)<=1000u &&
                   input.current_valid &&
                   (!data->thermal_shadow[seg].initialized ||
                    input.source_ms==data->thermal_shadow[seg].tick_ms ||
                    m->current.start_tick==data->thermal_shadow[seg].tick_ms) &&
                   m->balancing_mask[seg]==0u &&
                   (m->validity_flags&AMS_MEAS_BALANCE_RECOVERED)!=0u &&
                   isfinite(parallel) && parallel>0.0f &&
                   isfinite(m->current.rms_A) && m->current.rms_A>=0.0f &&
                   isfinite(e->r0_ohm) && e->r0_ohm>0.0f &&
                   isfinite(invr1) && invr1>0.0f)
                {
                    float icell=m->current.rms_A/parallel;
                    /* Same per-cell irreversible heat terms as the existing
                     * 2RC thermal model. Entropic/contact/balance heat remains
                     * uncalibrated and is covered only by advisory margins. */
                    input.heat_w=icell*icell*e->r0_ohm +
                        e->vp1_V*e->vp1_V*invr1 + e->vp2_V*e->vp2_V/0.004f;
                    input.heat_valid=true;
                }
                break;
            }
        }
        ams_thermal_observer_t next=data->thermal_shadow[seg];
        ams_thermal_step(&next,&data->thermal_config,&input);
        /* Publish a coherent small per-segment record for CLI readers. */
        taskENTER_CRITICAL();
        data->thermal_shadow[seg]=next;
        taskEXIT_CRITICAL();
    }
}

static bool collect_group_voltage_source(
    const ams_measurement_snapshot_t *measurement,
    const ams_ekf_config_t *cfg,
    uint8_t source,
    float *v_meas_V,
    uint16_t *valid_count)
{
    if ((measurement == NULL) || (cfg == NULL) ||
        (v_meas_V == NULL) || (valid_count == NULL))
    {
        return false;
    }

    float sum_v = 0.0f;
    uint16_t count = 0U;
    const uint32_t scan_age_limit_ms =
        measurement->voltage_complete_tick - measurement->acquisition_start_tick;
    for (uint16_t n = 0U; n < cfg->series_group_count; n++)
    {
        uint16_t group = (uint16_t)(cfg->first_series_group + n);
        uint8_t seg = (uint8_t)(group / NCELLS);
        uint8_t cell = (uint8_t)(group % NCELLS);

        if ((seg >= NSMBS) || (cell >= NCELLS))
        {
            continue;
        }

        const uint16_t bit = (uint16_t)(1u << cell);
        uint16_t source_mv = 0u;
        bool source_valid = false;
        if(source == AMS_ESTIMATOR_VOLTAGE_SOURCE_AVG8)
        {
            source_valid = ((measurement->cell_avg8_usable_mask[seg] & bit) != 0u);
            source_mv = measurement->cell_avg8_mv[seg][cell];
        }
        else if(source == AMS_ESTIMATOR_VOLTAGE_SOURCE_IIR)
        {
            source_valid = ((measurement->cell_iir_usable_mask[seg] & bit) != 0u);
            source_mv = measurement->cell_iir_mv[seg][cell];
        }
        else
        {
            source_valid = ((measurement->cell_usable_mask[seg] & bit) != 0u);
            source_mv = measurement->cell_mv[seg][cell];
        }

        /* A cached cell can remain usable for reporting after a missed read.
         * It cannot correct an EKF with current from this scan. */
        if(!source_valid || (measurement->cell_age_ms[seg][cell] > scan_age_limit_ms))
        {
            continue;
        }

        float v = (float)source_mv / 1000.0f;
        if(isfinite(v) && (v >= 0.5f) && (v <= 5.0f))
        {
            sum_v += v;
            count++;
        }
    }

    *v_meas_V = sum_v;
    *valid_count = count;
    return (count == cfg->series_group_count);
}

static void estimator_capture_voltage_products(
    ams_estimator_t *est,
    const ams_measurement_snapshot_t *measurement,
    uint8_t instance_index)
{
    if((est == NULL) || (measurement == NULL) ||
       (instance_index >= est->instance_count) ||
       (instance_index >= AMS_EKF_MAX_INSTANCES))
    {
        return;
    }

    const ams_ekf_config_t *cfg = &est->inst[instance_index].cfg;
    const uint16_t bit = (uint16_t)(1u << instance_index);
    float voltage = 0.0f;
    uint16_t count = 0u;

    est->voltage_raw_valid_mask &= (uint16_t)~bit;
    est->voltage_avg8_valid_mask &= (uint16_t)~bit;
    est->voltage_iir_valid_mask &= (uint16_t)~bit;

    if(collect_group_voltage_source(measurement, cfg,
                                    AMS_ESTIMATOR_VOLTAGE_SOURCE_RAW,
                                    &voltage, &count))
    {
        est->voltage_raw_valid_mask |= bit;
    }
    est->voltage_raw_V[instance_index] = voltage;
    est->voltage_raw_valid_count[instance_index] = count;

    voltage = 0.0f;
    count = 0u;
    if(collect_group_voltage_source(measurement, cfg,
                                    AMS_ESTIMATOR_VOLTAGE_SOURCE_AVG8,
                                    &voltage, &count))
    {
        est->voltage_avg8_valid_mask |= bit;
    }
    est->voltage_avg8_V[instance_index] = voltage;
    est->voltage_avg8_valid_count[instance_index] = count;

    voltage = 0.0f;
    count = 0u;
    if(collect_group_voltage_source(measurement, cfg,
                                    AMS_ESTIMATOR_VOLTAGE_SOURCE_IIR,
                                    &voltage, &count))
    {
        est->voltage_iir_valid_mask |= bit;
    }
    est->voltage_iir_V[instance_index] = voltage;
    est->voltage_iir_valid_count[instance_index] = count;
}

static bool estimator_selected_voltage(
    const ams_estimator_t *est,
    uint8_t instance_index,
    float *voltage_V,
    uint16_t *valid_count)
{
    if((est == NULL) || (voltage_V == NULL) || (valid_count == NULL) ||
       (instance_index >= est->instance_count) ||
       (instance_index >= AMS_EKF_MAX_INSTANCES))
    {
        return false;
    }

    const uint16_t bit = (uint16_t)(1u << instance_index);
#if AMS_ESTIMATOR_VOLTAGE_SOURCE == AMS_ESTIMATOR_VOLTAGE_SOURCE_AVG8
    *voltage_V = est->voltage_avg8_V[instance_index];
    *valid_count = est->voltage_avg8_valid_count[instance_index];
    return ((est->voltage_avg8_valid_mask & bit) != 0u);
#elif AMS_ESTIMATOR_VOLTAGE_SOURCE == AMS_ESTIMATOR_VOLTAGE_SOURCE_IIR
    *voltage_V = est->voltage_iir_V[instance_index];
    *valid_count = est->voltage_iir_valid_count[instance_index];
    return ((est->voltage_iir_valid_mask & bit) != 0u);
#else
    *voltage_V = est->voltage_raw_V[instance_index];
    *valid_count = est->voltage_raw_valid_count[instance_index];
    return ((est->voltage_raw_valid_mask & bit) != 0u);
#endif
}

static bool collect_group_temp(const ams_measurement_snapshot_t *measurement,
                               const ams_ekf_config_t *cfg,
                               float *temp_c)
{
    if ((measurement == NULL) || (cfg == NULL) || (temp_c == NULL))
    {
        return false;
    }

    float sum = 0.0f;
    uint16_t count = 0U;
    uint8_t first_seg = (uint8_t)(cfg->first_series_group / NCELLS);
    uint8_t last_seg = (uint8_t)((cfg->first_series_group + cfg->series_group_count - 1U) / NCELLS);

    for (uint8_t seg = first_seg; (seg <= last_seg) && (seg < NSMBS); seg++)
    {
        for (uint8_t sensor = 0U; sensor < NTEMPS; sensor++)
        {
            if((measurement->temp_usable_mask[seg] & (1UL << sensor)) == 0u)
            {
                continue;
            }
            float t = (float)measurement->temp_deci_c[seg][sensor] / 10.0f;
            if(isfinite(t) &&
               (t >= ESTIMATOR_HW_MIN_TEMP_C) &&
               (t <= ESTIMATOR_HW_MAX_TEMP_C))
            {
                sum += t;
                count++;
            }
        }
    }

    if (count > 0U)
    {
        *temp_c = sum / (float)count;
        return true;
    }

    *temp_c = 25.0f;
    return false;
}

static void estimator_saturating_add(uint32_t *value, uint32_t increment)
{
    if(value == NULL)
    {
        return;
    }
    if((UINT32_MAX - *value) < increment)
    {
        *value = UINT32_MAX;
    }
    else
    {
        *value += increment;
    }
}

static uint32_t estimator_sequence_distance(uint32_t newer, uint32_t older)
{
    if(newer > older)
    {
        return newer - older;
    }
    if(newer < older)
    {
        /* Measurement sequence zero is reserved, so the wrap is
         * UINT32_MAX -> 1 rather than UINT32_MAX -> 0. */
        return (UINT32_MAX - older) + newer;
    }
    return 0u;
}

static void estimator_mark_instances_fault(ams_estimator_t *est,
                                           uint32_t fault)
{
    if(est == NULL)
    {
        return;
    }

    for(uint8_t i = 0u;
        (i < est->instance_count) && (i < AMS_EKF_MAX_INSTANCES);
        i++)
    {
        if(est->inst[i].cfg.enabled != 0u)
        {
            est->inst[i].valid = 0u;
            est->inst[i].fault_flags = fault;
        }
    }
}

static bool estimator_dt_from_ticks(uint32_t newer_tick,
                                    uint32_t older_tick,
                                    float *dt_s)
{
    if(dt_s == NULL)
    {
        return false;
    }

    uint32_t dt_ms = (uint32_t)(newer_tick - older_tick);
    if((dt_ms < ESTIMATOR_EPOCH_MIN_DT_MS) ||
       (dt_ms > ESTIMATOR_EPOCH_MAX_DT_MS))
    {
        return false;
    }

    *dt_s = (float)dt_ms / 1000.0f;
    return true;
}

static bool estimator_step_with_soh(ams_estimator_t *est,
                                    uint8_t instance_index,
                                    float interval_current_A,
                                    float voltage_sample_current_A,
                                    float v_meas_V,
                                    float t_surf_C,
                                    float dt_s,
                                    uint32_t measurement_sequence,
                                    uint32_t measurement_tick,
                                    bool epoch_coherent,
                                    bool balance_recovered,
                                    bool current_calibration_confident,
                                    bool acquisition_current_trusted,
                                    float acquisition_current_uncertainty_A)
{
    if((est == NULL) || (instance_index >= est->instance_count) ||
       (instance_index >= AMS_EKF_MAX_INSTANCES))
    {
        return false;
    }

    ams_ekf_instance_t *inst = &est->inst[instance_index];
    ams_resistance_soh_t *soh = &est->resistance_soh[instance_index];
    uint32_t reject_flags = ams_resistance_soh_gate(
        inst,
        voltage_sample_current_A,
        epoch_coherent && (inst->valid != 0u),
        balance_recovered,
        current_calibration_confident);
    const bool acquisition_pending = !ams_ekf_acquisition_complete(inst);
    if(acquisition_pending)
    {
        reject_flags |= AMS_SOH_REJECT_ACQUISITION;
    }
    ams_ekf_r0_update_result_t r0_result =
        AMS_EKF_R0_UPDATE_NOT_REQUESTED;
    bool step_ok = ams_ekf_step_aligned(inst,
                                        interval_current_A,
                                        voltage_sample_current_A,
                                        v_meas_V,
                                        t_surf_C,
                                        dt_s,
                                        reject_flags == AMS_SOH_REJECT_NONE,
                                        acquisition_pending,
                                        &r0_result);
    /* A quiet endpoint alone does not establish a quiet interval. */
    const float acquisition_current_A = fmaxf(fabsf(interval_current_A),
                                               fabsf(voltage_sample_current_A));
    ams_ekf_acquisition_observe(inst,
                                acquisition_current_A,
                                acquisition_current_uncertainty_A,
                                v_meas_V,
                                t_surf_C,
                                measurement_tick,
                                acquisition_current_trusted,
                                step_ok);
    ams_resistance_soh_record(soh,
                              inst,
                              measurement_sequence,
                              measurement_tick,
                              current_calibration_confident,
                              reject_flags,
                              r0_result,
                              step_ok);
    return step_ok;
}

static void estimator_record_unusable_soh_epoch(
    ams_estimator_t *est,
    uint8_t instance_index,
    float i_pack_A,
    uint32_t measurement_sequence,
    uint32_t measurement_tick,
    bool balance_recovered,
    bool current_calibration_confident)
{
    if((est == NULL) || (instance_index >= est->instance_count) ||
       (instance_index >= AMS_EKF_MAX_INSTANCES))
    {
        return;
    }

    ams_ekf_instance_t *inst = &est->inst[instance_index];
    uint32_t reject_flags = ams_resistance_soh_gate(
        inst,
        i_pack_A,
        false,
        balance_recovered,
        current_calibration_confident);
    ams_resistance_soh_record(&est->resistance_soh[instance_index],
                              inst,
                              measurement_sequence,
                              measurement_tick,
                              current_calibration_confident,
                              reject_flags,
                              AMS_EKF_R0_UPDATE_NOT_REQUESTED,
                              false);
    ams_ekf_acquisition_observe(inst,
                                i_pack_A,
                                0.0f,
                                NAN,
                                NAN,
                                measurement_tick,
                                current_calibration_confident,
                                false);
}

static void estimator_publish_power_snapshot(app_data_t *data)
{
    if(data == NULL)
    {
        return;
    }

    const ams_power_can_snapshot_t snapshot =
        data->power_state.can_snapshot;
    taskENTER_CRITICAL();
    data->power_can_snapshot = snapshot;
    data->power_limit_fault =
        (snapshot.valid == 0u) || (snapshot.authority_valid == 0u);
    taskEXIT_CRITICAL();
}

static uint16_t estimator_count_bits32(uint32_t value)
{
    uint16_t count = 0u;
    while(value != 0u)
    {
        count = (uint16_t)(count + (uint16_t)(value & 1u));
        value >>= 1u;
    }
    return count;
}

/* The estimator task is the sole writer. The CAN task pins one published
 * buffer while copying, so construction is lock-free and publication needs
 * only a short pointer/index swap. A busy inactive buffer drops diagnostics. */
static void estimator_publish_tuning_snapshot(
    app_data_t *data,
    const ams_measurement_snapshot_t *measurement,
    uint32_t now)
{
#if AMS_ENABLE_TUNING_CAN
    if((data == NULL) || (measurement == NULL))
    {
        return;
    }

    ams_tuning_store_t *store = &data->tuning_store;
    uint8_t write_index;
    taskENTER_CRITICAL();
    write_index = store->published ?
        (uint8_t)(store->published_index ^ 1u) : 0u;
    if(store->reader_count[write_index] != 0u)
    {
        if(store->publication_drop_count != UINT32_MAX)
        {
            store->publication_drop_count++;
        }
        taskEXIT_CRITICAL();
        return;
    }
    taskEXIT_CRITICAL();

    ams_tuning_snapshot_t *out = &store->buffer[write_index];
    memset(out, 0, sizeof(*out));
    out->snapshot_sequence = store->next_sequence;
    out->measurement_sequence = measurement->sequence;
    out->estimator_step = data->estimator.step_count;
    out->source_tick_ms = now;
    out->instance_count = data->estimator.instance_count;
    if(out->instance_count > AMS_EKF_MAX_INSTANCES)
    {
        out->instance_count = AMS_EKF_MAX_INSTANCES;
    }

    for(uint8_t i = 0u; i < out->instance_count; i++)
    {
        const ams_ekf_instance_t *ekf = &data->estimator.inst[i];
        const ams_resistance_soh_t *soh =
            &data->estimator.resistance_soh[i];
        ams_tuning_segment_t *seg = &out->segment[i];
        seg->soc = ekf->soc;
        seg->vp1_v = ekf->vp1_V;
        seg->vp2_v = ekf->vp2_V;
        seg->r0_ohm = ekf->r0_ohm;
        seg->t_core_c = ekf->t_core_C;
        seg->p_soc = ekf->p_soc;
        seg->p_soc_vp1 = ekf->p_soc_vp1;
        seg->p_soc_vp2 = ekf->p_soc_vp2;
        seg->p_vp1 = ekf->p_vp1;
        seg->p_vp1_vp2 = ekf->p_vp1_vp2;
        seg->p_vp2 = ekf->p_vp2;
        seg->p_r0 = ekf->p_r0;
        seg->r_meas_v2 = ekf->r_meas_V2;
        seg->v_pred_v = ekf->v_pred_V;
        seg->innovation_v = ekf->innovation_V;
        seg->innovation_variance_v2 = ekf->innovation_variance_V2;
        seg->measured_v = ekf->last_v_meas_V;
        seg->current_a = ekf->last_i_pack_A;
        seg->surface_temp_c = ekf->last_t_surf_C;
        seg->step_count = ekf->step_count;
        seg->innovation_reject_count = ekf->innovation_reject_count;
        seg->dt_clamp_count = ekf->dt_clamp_count;
        seg->covariance_repair_count = ekf->covariance_repair_count;
        seg->fault_flags = ekf->fault_flags;
        seg->measurement_sequence = ekf->last_measurement_sequence;
        seg->current_sequence = measurement->current.sequence;
        seg->measurement_age_ms = now - measurement->publication_tick;
        seg->current_age_ms = now - measurement->current.latest_sample_tick;
        seg->model_domain_flags = ekf->model_domain_flags;
        seg->valid = ekf->valid;

        const ams_ekf_acquisition_t *acq = &ekf->acquisition;
        seg->acquisition_candidate_soc = acq->candidate_soc;
        seg->acquisition_ocv_cell_v = acq->candidate_ocv_cell_V;
        seg->acquisition_vp1_finish_v = acq->candidate_vp1_finish_V;
        seg->acquisition_vp2_finish_v = acq->candidate_vp2_finish_V;
        seg->acquisition_fit_rmse_mv_cell = acq->fit_rmse_mV_cell;
        seg->acquisition_fit_rcond = acq->fit_rcond;
        seg->acquisition_consensus_soc = acq->consensus_soc;
        seg->acquisition_dynamic_step_count = acq->dynamic_step_count;
        seg->acquisition_dynamic_update_count = acq->dynamic_update_count;
        seg->acquisition_anchor_count = acq->anchor_count;
        seg->acquisition_state = acq->state;
        seg->acquisition_reason = acq->reason;
        seg->acquisition_sample_count = acq->sample_count;
        seg->acquisition_reject_count = acq->reject_count;

        const uint16_t bit = (uint16_t)(1u << i);
        if((data->estimator.voltage_raw_valid_mask & bit) != 0u)
        {
            seg->voltage_valid_flags |= 0x01u;
            seg->voltage_raw_v = data->estimator.voltage_raw_V[i];
        }
        if((data->estimator.voltage_avg8_valid_mask & bit) != 0u)
        {
            seg->voltage_valid_flags |= 0x02u;
            seg->voltage_avg8_v = data->estimator.voltage_avg8_V[i];
        }
        if((data->estimator.voltage_iir_valid_mask & bit) != 0u)
        {
            seg->voltage_valid_flags |= 0x04u;
            seg->voltage_iir_v = data->estimator.voltage_iir_V[i];
        }
        if(i < NSMBS)
        {
            seg->fresh_temp_count =
                estimator_count_bits32(measurement->temp_usable_mask[i]);
        }

        seg->reference_r0_ohm = soh->reference_cell_r0_ohm;
        seg->resistance_growth_ratio = soh->resistance_growth_ratio;
        seg->r0_variance_ohm2 = soh->r0_variance_ohm2;
        seg->soh_reject_flags = soh->last_reject_flags;
        seg->soh_confidence_pct = soh->observation_confidence_pct;
        seg->soh_status_flags = soh->status_flags;
        seg->soh_accepted_count = (soh->accepted_count > 255u) ?
                                  255u : (uint8_t)soh->accepted_count;
        seg->soh_rejected_count = (soh->rejected_count > 255u) ?
                                  255u : (uint8_t)soh->rejected_count;
    }

    const ams_power_state_t *power = &data->power_state;
    out->reason_flags = power->published_result.reason_flags;
    out->power_valid = power->published_result.valid;
    out->power_authority_valid = power->published_result.authority_valid;
    for(uint8_t h = 0u; h < AMS_SOP_HORIZONS; h++)
    {
        ams_tuning_sop_horizon_t *dst = &out->horizon[h];
        dst->raw_model_discharge_a =
            power->raw_result.model_discharge_current_a[h];
        dst->raw_model_charge_a = power->raw_result.model_charge_current_a[h];
        dst->strategy_discharge_a =
            power->strategy_limited_result.discharge_current_a[h];
        dst->strategy_charge_a =
            power->strategy_limited_result.charge_current_a[h];
        dst->final_discharge_a = power->published_result.discharge_current_a[h];
        dst->final_charge_a = power->published_result.charge_current_a[h];
        dst->discharge_power_w = power->published_result.discharge_power_w[h];
        dst->charge_power_w = power->published_result.charge_power_w[h];
        dst->discharge_min_cell_v =
            power->published_result.discharge_extrema[h].minimum_cell_voltage_v;
        dst->charge_max_cell_v =
            power->published_result.charge_extrema[h].maximum_cell_voltage_v;
        dst->discharge_binding = power->published_result.discharge_binding[h];
        dst->charge_binding = power->published_result.charge_binding[h];
        dst->discharge_segment =
            power->published_result.discharge_limiting_segment[h];
        dst->discharge_cell = power->published_result.discharge_limiting_cell[h];
        dst->charge_segment = power->published_result.charge_limiting_segment[h];
        dst->charge_cell = power->published_result.charge_limiting_cell[h];
        out->fuse_cap_a[h] = power->fuse_result.discharge_current_cap_a[h];
        out->hardware_discharge_cap_a[h] =
            power->sop_config.discharge_current_max_a[h];
    }
    out->fuse_utilization = power->fuse_result.utilization;
    out->fuse_temperature_c = power->fuse_result.estimated_fuse_temperature_c;
    out->fuse_derating = power->fuse_result.temperature_derating;
    out->fuse_effective_current_a = power->fuse_result.effective_current_a;
    out->fuse_equivalent_current_a = power->fuse_result.equivalent_25c_current_a;
    out->fuse_typical_melt_time_s = power->fuse_result.typical_melt_time_s;
    out->fuse_usable_melt_time_s = power->fuse_result.usable_melt_time_s;
    out->fuse_reason_flags = power->fuse_result.reason_flags;
    out->fuse_valid = power->fuse_result.valid;
    out->fuse_authority_valid = power->fuse_result.authority_valid;
    out->fuse_budget_exhausted = power->fuse_result.budget_exhausted;

    taskENTER_CRITICAL();
    store->published_index = write_index;
    store->published = true;
    store->next_sequence++;
    taskEXIT_CRITICAL();
#else
    (void)data;
    (void)measurement;
    (void)now;
#endif
}

static void estimator_invalidate_power(app_data_t *data,
                                       uint32_t now,
                                       uint32_t reason_flags)
{
    if(data == NULL)
    {
        return;
    }
    ams_power_state_invalidate(&data->power_state, now, reason_flags);
    ams_power_state_fuse_heat_missed(&data->power_state, now);
    estimator_publish_power_snapshot(data);
}

static bool estimator_update_power(app_data_t *data,
                                   const ams_measurement_snapshot_t *measurement,
                                   uint32_t now,
                                   float elapsed_s)
{
    if((data == NULL) || (measurement == NULL))
    {
        return false;
    }

    if(!ams_sop_config_valid(&data->power_state.sop_config) ||
       !ams_soh_config_valid(&data->power_state.soh_config))
    {
        ams_power_state_init(&data->power_state);
    }

    ams_power_policy_t policy;
    memset(&policy, 0, sizeof(policy));
    taskENTER_CRITICAL();
    const state_t state = data->state;
    const bool bms_permitted = data->bms_state &&
                               !data->bms_output_inhibit &&
                               !data->hard_fault;
    const bool charger_healthy = !data->charger_fault;
#if AMS_ENABLE_MISSION_CAN
    const ams_mission_request_state_t mission_request =
        data->mission_request;
#endif
    taskEXIT_CRITICAL();

    if(state == STATE_DISCARGE)
    {
        policy.operating_mode = AMS_SOP_MODE_DRIVE;
        policy.discharge_authorized = bms_permitted ? 1u : 0u;
        policy.regen_authorized =
            (bms_permitted && (AMS_REGEN_TARGET_VALIDATED != 0)) ? 1u : 0u;
    }
    else if(state == STATE_CHARGE)
    {
        policy.operating_mode = AMS_SOP_MODE_CHARGE;
        policy.charger_authorized =
            (bms_permitted && charger_healthy) ? 1u : 0u;
    }
    else
    {
        policy.operating_mode = AMS_SOP_MODE_IDLE;
    }
    policy.current_calibrated =
        (AMS_CURRENT_CALIBRATION_VALIDATED != 0) ? 1u : 0u;
    policy.current_polarity_validated =
        (AMS_CURRENT_POLARITY_VALIDATED != 0) ? 1u : 0u;
    policy.fuse_model_validated =
        (AMS_FUSE_MODEL_VALIDATED != 0) ? 1u : 0u;
    policy.fuse_first_drive_reviewed = AMS_FUSE_FIRST_DRIVE_REVIEWED;
#if AMS_ENABLE_MISSION_CAN
    policy.requested_mission = mission_request.requested_profile;
    policy.mission_request_valid =
        ams_mission_request_fresh(&mission_request, now) ? 1u : 0u;
    policy.stationary_confirmed = mission_request.stationary_confirmed;
#else
    policy.requested_mission = AMS_MISSION_ENDURANCE;
    policy.mission_request_valid = 0u;
    policy.stationary_confirmed = 0u;
#endif

    const bool valid = ams_power_state_update(&data->power_state,
                                               measurement,
                                               &data->estimator,
                                               &policy,
                                               now,
                                               elapsed_s);
    estimator_publish_power_snapshot(data);
    return valid;
}

#if AMS_ENABLE_HIL_CAN
static bool hil_meas_fresh(const ams_hil_meas_t *measurement, uint32_t now)
{
    if(measurement == NULL)
    {
        return false;
    }

    return ((measurement->fresh != 0U) &&
            ((now - measurement->last_rx_tick) <= ESTIMATOR_HIL_TIMEOUT_TICKS) &&
            isfinite(measurement->v_pack_V) &&
            isfinite(measurement->i_pack_A) &&
            isfinite(measurement->t_surf_C));
}
#endif

TaskHandle_t estimator_task_start(app_data_t *data)
{
    if (data == NULL)
    {
        return NULL;
    }

    if (estimator_task_handle == NULL)
    {
        estimator_task_handle = xTaskCreateStatic(estimator_task_fn,
                                                   "estimator task",
                                                   ESTIMATOR_STACK_WORDS,
                                                   (void *)data,
                                                   EST_PRIO,
                                                   estimator_task_stack,
                                                   &estimator_task_tcb);
    }

    return estimator_task_handle;
}

bool estimator_task_update(app_data_t *data, uint32_t now, float cc_dt_s)
{
#if !AMS_ENABLE_HIL_CAN
    (void)cc_dt_s;
#endif
    if ((data == NULL) || (data->estimator.enabled == 0U) ||
        (data->estimator.instance_count == 0U))
    {
        return false;
    }

#if AMS_ENABLE_HIL_CAN
    ams_hil_meas_t hil_measurement;
    taskENTER_CRITICAL();
    hil_measurement = data->hil.meas;
    taskEXIT_CRITICAL();
    bool use_hil = hil_meas_fresh(&hil_measurement, now);
#else
    const bool use_hil = false;
#endif

    if(use_hil)
    {
        /* Pack-only HIL frames lack segment thermal provenance. */
        estimator_update_thermal_shadow(data, NULL, now);
#if AMS_ENABLE_HIL_CAN
        data->estimator.voltage_compare_sequence = 0u;
        data->estimator.voltage_raw_valid_mask = 0u;
        data->estimator.voltage_avg8_valid_mask = 0u;
        data->estimator.voltage_iir_valid_mask = 0u;
        bool new_hil_epoch = (data->estimator.hil_counter_seen == 0u) ||
                             (hil_measurement.counter !=
                              data->estimator.last_hil_counter) ||
                             (hil_measurement.last_rx_tick !=
                              data->estimator.last_hil_tick);
        if(!new_hil_epoch)
        {
            estimator_saturating_add(
                &data->estimator.repeated_measurement_count, 1u);
            if((uint32_t)(now - data->power_can_snapshot.measurement_timestamp_ms) >
               (uint32_t)data->power_state.sop_config.max_measurement_age_ms)
            {
                estimator_invalidate_power(data, now,
                    AMS_SOP_REASON_MEASUREMENT_STALE |
                    AMS_SOP_REASON_INCOMPLETE_TOPOLOGY);
            }
            return !data->estimator_fault;
        }

        float dt_s = cc_dt_s;
        bool dt_valid = true;
        if(data->estimator.hil_counter_seen != 0u)
        {
            dt_valid = estimator_dt_from_ticks(hil_measurement.last_rx_tick,
                                               data->estimator.last_hil_tick,
                                               &dt_s);
        }
        else
        {
            if(!isfinite(dt_s) || (dt_s < 0.001f) || (dt_s > 1.0f))
            {
                dt_s = AMS_EKF_DEFAULT_DT_S;
            }
        }

        data->estimator.hil_counter_seen = 1u;
        data->estimator.last_hil_counter = hil_measurement.counter;
        data->estimator.last_hil_tick = hil_measurement.last_rx_tick;

        if(!dt_valid)
        {
            estimator_saturating_add(
                &data->estimator.epoch_timing_fault_count, 1u);
            estimator_mark_instances_fault(&data->estimator,
                                           AMS_EKF_FAULT_EPOCH_TIMING);
            for(uint8_t i = 0u;
                (i < data->estimator.instance_count) &&
                (i < AMS_EKF_MAX_INSTANCES);
                i++)
            {
                if(data->estimator.inst[i].cfg.enabled != 0u)
                {
                    estimator_record_unusable_soh_epoch(
                        &data->estimator,
                        i,
                        hil_measurement.i_pack_A,
                        (uint32_t)hil_measurement.counter,
                        hil_measurement.last_rx_tick,
                        true,
                        true);
                }
            }
        }
        else
        {
            (void)ams_estimator_cc_step(&data->estimator,
                                        hil_measurement.i_pack_A,
                                        dt_s);
            for(uint8_t i = 0u;
                (i < data->estimator.instance_count) &&
                (i < AMS_EKF_MAX_INSTANCES);
                i++)
            {
                ams_ekf_instance_t *inst = &data->estimator.inst[i];
                if(inst->cfg.enabled == 0u)
                {
                    continue;
                }

                if((inst->cfg.first_series_group == 0u) &&
                   (inst->cfg.series_group_count == AMS_EKF_PACK_SERIES_GROUPS))
                {
                    (void)estimator_step_with_soh(
                        &data->estimator,
                        i,
                        hil_measurement.i_pack_A,
                        hil_measurement.i_pack_A,
                        hil_measurement.v_pack_V,
                        hil_measurement.t_surf_C,
                        dt_s,
                        (uint32_t)hil_measurement.counter,
                        hil_measurement.last_rx_tick,
                        true,
                        true,
                        true,
                        true,
                        0.0f);
                    inst->last_measurement_sequence =
                        (uint32_t)hil_measurement.counter;
                    inst->last_voltage_tick = hil_measurement.last_rx_tick;
                }
                else
                {
                    inst->valid = 0u;
                    inst->fault_flags = AMS_EKF_FAULT_STALE_INPUT;
                    estimator_record_unusable_soh_epoch(
                        &data->estimator,
                        i,
                        hil_measurement.i_pack_A,
                        (uint32_t)hil_measurement.counter,
                        hil_measurement.last_rx_tick,
                        true,
                        true);
                }
            }
            ams_estimator_acquisition_resolve(&data->estimator);
        }

        ams_estimator_refresh_summary(&data->estimator,
                                      AMS_ESTIMATOR_INPUT_HIL_CAN,
                                      now);
        data->estimator_fault =
            (data->estimator.fault_flags != AMS_EKF_FAULT_NONE);
        /* The current HIL contract has one pack estimator frame. Keep the
         * authority output fail-zero until segment-state HIL frames exist. */
        estimator_invalidate_power(data, now,
            AMS_SOP_REASON_INCOMPLETE_TOPOLOGY);
        return !data->estimator_fault;
#endif
    }

    /* The estimator task is the sole caller in production. Keep the large
     * immutable epoch copy in static task-owned RAM rather than consuming a
     * substantial fraction of the 6 KiB estimator stack before entering the
     * EKF call chain. */
    static ams_measurement_snapshot_t measurement;
    if(!ams_measurement_store_copy_latest(&data->measurement_store,
                                          &measurement))
    {
        estimator_update_thermal_shadow(data, NULL, now);
        estimator_mark_instances_fault(&data->estimator,
                                       AMS_EKF_FAULT_STALE_INPUT);
        ams_estimator_refresh_summary(&data->estimator,
                                      AMS_ESTIMATOR_INPUT_HARDWARE,
                                      now);
        data->estimator_fault = true;
        estimator_invalidate_power(data, now,
                                   AMS_SOP_REASON_MEASUREMENT_INVALID);
        return false;
    }

    estimator_update_thermal_shadow(data, &measurement, now);

    /* A stopped ADBMS publisher must not leave the last advisory estimate
     * healthy forever merely because the static snapshot remains readable. */
    if((uint32_t)(now - measurement.publication_tick) >
       ESTIMATOR_HW_TIMEOUT_TICKS)
    {
        estimator_update_thermal_shadow(data, NULL, now);
        estimator_mark_instances_fault(&data->estimator,
                                       AMS_EKF_FAULT_STALE_INPUT);
        ams_estimator_refresh_summary(&data->estimator,
                                      AMS_ESTIMATOR_INPUT_HARDWARE,
                                      now);
        data->estimator_fault = true;
        if((uint32_t)(now - measurement.publication_tick) > ESTIMATOR_LIMIT_KEEP_MS)
        {
            estimator_invalidate_power(data, now,
                                       AMS_SOP_REASON_MEASUREMENT_STALE);
        }
        return false;
    }

    if(measurement.sequence ==
       data->estimator.last_consumed_measurement_sequence)
    {
        estimator_saturating_add(&data->estimator.repeated_measurement_count,
                                 1u);
        if(((uint32_t)(now - measurement.publication_tick) >
            (AMS_TEST_RELAXED ? ESTIMATOR_LIMIT_KEEP_MS :
             (uint32_t)data->power_state.sop_config.max_measurement_age_ms)) ||
           (ams_power_state_hold_left_ms(&data->power_state, now) == 0u))
        {
            estimator_invalidate_power(data, now,
                                       AMS_SOP_REASON_MEASUREMENT_STALE);
        }
        return !data->estimator_fault;
    }

    uint32_t sequence_distance = 1u;
    if(data->estimator.last_consumed_measurement_sequence != 0u)
    {
        sequence_distance = estimator_sequence_distance(
            measurement.sequence,
            data->estimator.last_consumed_measurement_sequence);
        if(sequence_distance > 1u)
        {
            estimator_saturating_add(&data->estimator.missed_measurement_count,
                                     sequence_distance - 1u);
        }
    }

    float dt_s = AMS_EKF_DEFAULT_DT_S;
    bool dt_valid = true;
    if(data->estimator.last_consumed_measurement_sequence != 0u)
    {
        dt_valid = estimator_dt_from_ticks(measurement.voltage_complete_tick,
                                           data->estimator.last_voltage_tick,
                                           &dt_s);
    }

    bool current_contiguous = measurement.current.valid;
    double charge_delta_As = measurement.current.charge_As;
#if AMS_ENABLE_BENCH_PASSIVE_RING_ESTIMATOR
    /* The five-SMB passive ring has no pack-current path.  Keep this
     * assumption local to the advisory EKF: the measurement snapshot remains
     * invalid for current, so SoH, SoP and every authority consumer still
     * fail closed. */
    const bool passive_ring_current_fallback = !measurement.current.valid;
#else
    const bool passive_ring_current_fallback = false;
#endif
    if(data->estimator.current_total_initialized != 0u)
    {
        charge_delta_As = measurement.current.total_charge_As -
                          data->estimator.last_current_total_charge_As;
        current_contiguous = current_contiguous &&
            (measurement.current.total_invalid_sample_count ==
             data->estimator.last_current_total_invalid_sample_count);
    }
    if(passive_ring_current_fallback)
    {
        current_contiguous = true;
        charge_delta_As = 0.0;
    }

    data->estimator.last_current_total_charge_As =
        measurement.current.total_charge_As;
    data->estimator.last_current_total_invalid_sample_count =
        measurement.current.total_invalid_sample_count;
    data->estimator.current_total_initialized =
        passive_ring_current_fallback ? 0u : 1u;

    bool charge_valid = current_contiguous && isfinite(charge_delta_As);
    if(charge_valid)
    {
        charge_valid = ams_estimator_cc_apply_charge(&data->estimator,
                                                     charge_delta_As);
    }

    const float interval_current_A = dt_valid ?
        (float)(charge_delta_As / (double)dt_s) : 0.0f;
    /* The current window is closed at voltage completion. latest_A is
     * the most recent valid current sample available at that boundary. */
    const float voltage_sample_current_A = passive_ring_current_fallback ?
        0.0f : measurement.current.latest_A;

    /* Estimator continuity is segment-local for voltage/temperature. A bad
     * cell/temperature in one segment must not force healthy segment EKFs to
     * throw away a coherent current epoch. Raw-cell safety and SoP authority
     * still consume the global validity flags independently; this only keeps
     * the advisory estimator partitioned. estimator_selected_voltage() and
     * collect_group_temp() below remain the per-segment validity gates. */
    bool hardware_inputs_ready =
        (((measurement.validity_flags & AMS_MEAS_VALID_CURRENT) != 0u) ||
         passive_ring_current_fallback) &&
        ((measurement.validity_flags & AMS_MEAS_BALANCE_RECOVERED) != 0u) &&
        dt_valid && charge_valid && isfinite(interval_current_A);
    const bool balance_recovered =
        ((measurement.validity_flags & AMS_MEAS_BALANCE_RECOVERED) != 0u);
    const bool current_calibration_confident =
        (AMS_CURRENT_POLARITY_VALIDATED != 0) &&
        (AMS_CURRENT_CALIBRATION_VALIDATED != 0) &&
        measurement.current.calibration_record_confident &&
        (measurement.current.calibration_id != 0u);
#if AMS_ENABLE_BENCH_PASSIVE_RING_ESTIMATOR
    const bool acquisition_current_trusted = true;
    const float acquisition_current_uncertainty_A =
        AMS_BENCH_PASSIVE_RING_CURRENT_UNCERTAINTY_A;
#else
    const bool acquisition_current_trusted =
        measurement.current.valid &&
        measurement.current.calibration_record_confident &&
        (measurement.current.calibration_id != 0u) &&
        (measurement.current.uncertainty_mA != UINT16_MAX);
    const float acquisition_current_uncertainty_A =
        (acquisition_current_trusted ?
         ((float)measurement.current.uncertainty_mA / 1000.0f) : 0.0f);
#endif

    if(!dt_valid)
    {
        estimator_saturating_add(&data->estimator.epoch_timing_fault_count, 1u);
    }

    data->estimator.voltage_compare_sequence = measurement.sequence;
    data->estimator.voltage_raw_valid_mask = 0u;
    data->estimator.voltage_avg8_valid_mask = 0u;
    data->estimator.voltage_iir_valid_mask = 0u;

    for(uint8_t i = 0u;
        (i < data->estimator.instance_count) && (i < AMS_EKF_MAX_INSTANCES);
        i++)
    {
        ams_ekf_instance_t *inst = &data->estimator.inst[i];
        if(inst->cfg.enabled == 0u)
        {
            continue;
        }

        float v_meas_V = 0.0f;
        float t_surf_C = 25.0f;
        uint16_t valid_voltage_count = 0u;
        estimator_capture_voltage_products(&data->estimator, &measurement, i);
        bool voltage_ok = estimator_selected_voltage(&data->estimator, i,
                                                     &v_meas_V,
                                                     &valid_voltage_count);
        bool temp_ok = collect_group_temp(&measurement,
                                          &inst->cfg,
                                          &t_surf_C);
#if AMS_ENABLE_BENCH_PASSIVE_RING_ESTIMATOR
        if(!temp_ok)
        {
            /* Automatic validated temperature scans remain enabled. If this
             * epoch lacks usable temperatures, the passive OCV observer may
             * use its room-temperature fallback. This fallback is never
             * published as a valid measurement or consumed by SoH/SoP. */
            t_surf_C = AMS_BENCH_PASSIVE_RING_TEMP_C;
            temp_ok = true;
        }
#endif

        if(hardware_inputs_ready && isfinite(voltage_sample_current_A) &&
           voltage_ok && temp_ok)
        {
            (void)estimator_step_with_soh(
                &data->estimator,
                i,
                interval_current_A,
                voltage_sample_current_A,
                v_meas_V,
                t_surf_C,
                dt_s,
                measurement.sequence,
                measurement.voltage_complete_tick,
                true,
                balance_recovered,
                current_calibration_confident,
                acquisition_current_trusted,
                acquisition_current_uncertainty_A);
        }
        else
        {
            if(hardware_inputs_ready)
            {
                (void)ams_ekf_predict_without_measurement(inst, interval_current_A, dt_s);
            }
            else
            {
                inst->valid = 0u;
                inst->fault_flags = dt_valid ? AMS_EKF_FAULT_BAD_INPUT :
                                               AMS_EKF_FAULT_EPOCH_TIMING;
            }
            estimator_record_unusable_soh_epoch(
                &data->estimator,
                i,
                voltage_sample_current_A,
                measurement.sequence,
                measurement.voltage_complete_tick,
                balance_recovered,
                current_calibration_confident);
        }
        inst->last_measurement_sequence = measurement.sequence;
        inst->last_voltage_tick = measurement.voltage_complete_tick;
    }

    ams_estimator_acquisition_resolve(&data->estimator);

    data->estimator.last_consumed_measurement_sequence = measurement.sequence;
    data->estimator.last_voltage_tick = measurement.voltage_complete_tick;
    ams_estimator_refresh_summary(&data->estimator,
                                  AMS_ESTIMATOR_INPUT_HARDWARE,
                                  now);
    data->estimator_fault =
        (data->estimator.fault_flags != AMS_EKF_FAULT_NONE);
    (void)estimator_update_power(data, &measurement, now, dt_s);
    estimator_publish_tuning_snapshot(data, &measurement, now);

    ams_weak_cell_t weak_cell = data->weak_cell;
    ams_weak_cell_update(&weak_cell, &measurement, &data->estimator);
    taskENTER_CRITICAL();
    data->weak_cell = weak_cell;
    taskEXIT_CRITICAL();
    return !data->estimator_fault;
}

_Static_assert((2u * ESTIMATOR_BACKUP_PERIOD_MS) < AMS_HEARTBEAT_ESTIMATOR_TIMEOUT_MS,
               "one missed wake-up must not look like a dead estimator");

void estimator_task_fn(void *argument)
{
    app_data_t *data = (app_data_t *)argument;
    if (data == NULL)
    {
        vTaskDelete(NULL);
        return;
    }

    ams_estimator_init_default(&data->estimator);
    ams_power_state_init(&data->power_state);
#if AMS_VEHICLE_60S
    estimator_restore_fuse_checkpoint(&data->power_state);
#endif
    ams_thermal_default_config(&data->thermal_config);
    /* Keep thermal parameters aligned with the existing per-cell SoP model. */
    data->thermal_config.cc=data->power_state.sop_config.core_thermal_capacity_j_per_k;
    data->thermal_config.cs=data->power_state.sop_config.surface_thermal_capacity_j_per_k;
    data->thermal_config.rcs=data->power_state.sop_config.core_surface_resistance_k_per_w;
    data->thermal_config.rsa=data->power_state.sop_config.surface_ambient_resistance_k_per_w;
    for(uint8_t i=0u;i<AMS_THERMAL_SEGMENTS;i++)
        ams_thermal_init(&data->thermal_shadow[i]);
    estimator_publish_power_snapshot(data);

    uint32_t last_entry = osKernelGetTickCount();
    uint32_t entry;
    TickType_t counted = xTaskGetTickCount();
    for (;;)
    {
        task_wait_count(&counted, pdMS_TO_TICKS(ESTIMATOR_BACKUP_PERIOD_MS));
        entry = osKernelGetTickCount();
        float cc_dt_s = (float)(entry - last_entry) / 1000.0f;
        last_entry = entry;

#if AMS_VEHICLE_60S
        estimator_invalidate_fuse_checkpoint();
        const uint32_t previous_fuse_update = data->power_state.fuse.update_count;
#endif
        (void)estimator_task_update(data, entry, cc_dt_s);
#if AMS_VEHICLE_60S
        estimator_checkpoint_parked_fuse(
            data, data->power_state.fuse.update_count != previous_fuse_update,
            entry);
#endif
        ams_heartbeat_kick(data, AMS_HEARTBEAT_ESTIMATOR,
                           osKernelGetTickCount());
#if defined(AMS_HOST_TEST) && AMS_HOST_TEST
        ams_task_delay_until(entry + (1000U / ESTIMATOR_FREQ));
#else
        /* Wake in time to end a held limit when no new scan arrives. */
        uint32_t wait_ms = ams_power_state_hold_left_ms(&data->power_state,
                                                       osKernelGetTickCount());
        if(wait_ms > ESTIMATOR_BACKUP_PERIOD_MS)
        {
            wait_ms = ESTIMATOR_BACKUP_PERIOD_MS;
        }
        else if(wait_ms == 0u)
        {
            wait_ms = 1u;
        }
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait_ms));
#endif
    }
}
