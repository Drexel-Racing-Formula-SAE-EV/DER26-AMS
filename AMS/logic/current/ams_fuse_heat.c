/*
 * ams_fuse_heat.c
 * Author: Mahad Faisal* (2026)
 *
 * New main-fuse heat model, watching only. See ams_fuse_heat.h.
 */

#include "logic/current/ams_fuse_heat.h"

#include <math.h>
#include <stddef.h>

#include "logic/current/ams_fuse_observer.h"

/* {cooling time s, weight per A^2}. Printed by
 * sim/models/fuse_heat/fit_stages.py from the melt curve in
 * ams_fuse_observer.c. A new curve or a bench test changes only this table. */
static const ams_fuse_heat_stage_t FUSE_HEAT_STAGES[AMS_FUSE_HEAT_STAGES] = {
    {0.007029f, 1.601e-06f},
    {0.2593f, 2.976e-06f},
    {3.247f, 1.066e-05f},
    {40.54f, 2.909e-05f},
};

/* 100% heat is the heat of this current held forever at 25 C. */
#define FUSE_RATING_A        AMS_FUSE_EAC14_80_RATED_CURRENT_A
/* Power-on heat: as if this current had been running for a long time. */
#define START_CURRENT_A      70.0f
/* Same fuse temperature and derating rules as ams_fuse_observer.c. */
#define FUSE_ABOVE_CELL_C    15.0f
#define MINIMUM_DERATING     0.75f
/* Up to FLOOR_FADE_START heat the limit stays at or above the continuous
 * rating. The floor then fades to 0 A at FLOOR_FADE_END. */
#define FLOOR_FADE_START     1.5f
#define FLOOR_FADE_END       2.0f
/* Longer than this without a good reading: do not trust the cooling. */
#define GAP_MS               1000u

const ams_fuse_heat_stage_t *ams_fuse_heat_stages(void)
{
    return FUSE_HEAT_STAGES;
}

static float full_heat(void)
{
    float weight = 0.0f;
    for(uint8_t i = 0u; i < AMS_FUSE_HEAT_STAGES; i++)
    {
        weight += FUSE_HEAT_STAGES[i].weight_per_a2;
    }
    return weight * FUSE_RATING_A * FUSE_RATING_A;
}

float ams_fuse_heat_stage_share(const ams_fuse_heat_t *model, uint8_t stage)
{
    return ((model != NULL) && (stage < AMS_FUSE_HEAT_STAGES)) ?
        model->stage[stage] / full_heat() : 0.0f;
}

static float derating_at(float hottest_cell_c)
{
    return ams_fuse_temperature_derating(hottest_cell_c + FUSE_ABOVE_CELL_C,
                                         MINIMUM_DERATING);
}

/* Exact for a constant current, so the step size does not matter. */
static void step_stages(float stage[AMS_FUSE_HEAT_STAGES],
                        float equivalent_a,
                        float dt_s)
{
    for(uint8_t i = 0u; i < AMS_FUSE_HEAT_STAGES; i++)
    {
        const float steady = FUSE_HEAT_STAGES[i].weight_per_a2 *
                             equivalent_a * equivalent_a;
        stage[i] += -expm1f(-dt_s / FUSE_HEAT_STAGES[i].tau_s) *
                    (steady - stage[i]);
    }
}

static void raise_to_start_heat(ams_fuse_heat_t *model, float derating)
{
    const float equivalent_a = START_CURRENT_A / derating;
    for(uint8_t i = 0u; i < AMS_FUSE_HEAT_STAGES; i++)
    {
        model->stage[i] = fmaxf(model->stage[i],
            FUSE_HEAT_STAGES[i].weight_per_a2 * equivalent_a * equivalent_a);
    }
}

/* The current that reaches 100% heat exactly at the end of the window. */
static float limit_for_window(const ams_fuse_heat_t *model,
                              float derating,
                              float window_s,
                              float hard_limit_a)
{
    if(model->heat >= FLOOR_FADE_END)
    {
        return 0.0f;
    }
    float room = full_heat();
    float gain = 0.0f;
    for(uint8_t i = 0u; i < AMS_FUSE_HEAT_STAGES; i++)
    {
        const float heated = -expm1f(-window_s / FUSE_HEAT_STAGES[i].tau_s);
        room -= model->stage[i] * (1.0f - heated);
        gain += FUSE_HEAT_STAGES[i].weight_per_a2 * heated;
    }
    const float limit_a = derating * sqrtf(fmaxf(0.0f, room) / gain) -
                          model->uncertainty_a;

    const float fade = (FLOOR_FADE_END - model->heat) /
                       (FLOOR_FADE_END - FLOOR_FADE_START);
    const float floor_a = (FUSE_RATING_A * derating - model->uncertainty_a) *
                          fminf(1.0f, fade);
    return fminf(hard_limit_a, fmaxf(0.0f, fmaxf(limit_a, floor_a)));
}

void ams_fuse_heat_update(ams_fuse_heat_t *model,
                          const ams_sop_config_t *sop_cfg,
                          const ams_fuse_heat_input_t *input)
{
    if((model == NULL) || (sop_cfg == NULL) || (input == NULL))
    {
        return;
    }

    const bool current_ok = input->current_valid && isfinite(input->rms_a) &&
        isfinite(input->uncertainty_a) && (input->uncertainty_a >= 0.0f);
    const bool temperature_ok = input->temperature_valid &&
        isfinite(input->hottest_cell_c);
    const bool good = current_ok && temperature_ok;

    if(!model->started && !good)
    {
        return;
    }
    /* A bad reading keeps the last good value. */
    if(current_ok)
    {
        model->rms_a = fabsf(input->rms_a);
        model->uncertainty_a = input->uncertainty_a;
    }
    if(temperature_ok)
    {
        model->hottest_cell_c = input->hottest_cell_c;
    }
    const float derating = derating_at(model->hottest_cell_c);

    if(!model->started)
    {
        raise_to_start_heat(model, derating);
        model->started = true;
        model->tick_ms = input->tick_ms;
        for(uint8_t h = 0u; h < AMS_SOP_HORIZONS; h++)
        {
            model->lowest_discharge_limit_a[h] =
                sop_cfg->discharge_current_max_a[h];
        }
    }

    /* A reading can end just before a missed one was already counted. */
    const int32_t dt_ms = (int32_t)(input->tick_ms - model->tick_ms);
    if(dt_ms > 0)
    {
        float before[AMS_FUSE_HEAT_STAGES];
        for(uint8_t i = 0u; i < AMS_FUSE_HEAT_STAGES; i++)
        {
            before[i] = model->stage[i];
        }
        step_stages(model->stage,
                    (model->rms_a + model->uncertainty_a) / derating,
                    (float)dt_ms / 1000.0f);
        model->tick_ms = input->tick_ms;

        const uint32_t bad_before = model->bad_ms;
        const uint32_t unseen = bad_before + (uint32_t)dt_ms;
        const bool gap = (uint32_t)dt_ms > GAP_MS;
        if(gap || (!current_ok && (unseen > GAP_MS)))
        {
            /* Take no credit for cooling that nobody measured. */
            for(uint8_t i = 0u; i < AMS_FUSE_HEAT_STAGES; i++)
            {
                model->stage[i] = fmaxf(model->stage[i], before[i]);
            }
            raise_to_start_heat(model, derating);
            if((bad_before <= GAP_MS) && (model->restart_count != UINT32_MAX))
            {
                model->restart_count++;
            }
        }
        model->bad_ms = current_ok ? 0u :
            ((unseen < bad_before) ? UINT32_MAX : unseen);
    }
    else if(current_ok)
    {
        model->bad_ms = 0u;
    }

    float total = 0.0f;
    for(uint8_t i = 0u; i < AMS_FUSE_HEAT_STAGES; i++)
    {
        total += model->stage[i];
    }
    model->heat = total / full_heat();
    model->peak_heat = fmaxf(model->peak_heat, model->heat);
    model->valid = good;
    for(uint8_t h = 0u; h < AMS_SOP_HORIZONS; h++)
    {
        model->discharge_limit_a[h] = good ? limit_for_window(
            model, derating, sop_cfg->horizons_s[h],
            sop_cfg->discharge_current_max_a[h]) : 0.0f;
        model->charge_limit_a[h] = good ? limit_for_window(
            model, derating, sop_cfg->horizons_s[h],
            sop_cfg->charge_current_max_a[h]) : 0.0f;
        if(good)
        {
            model->lowest_discharge_limit_a[h] = fminf(
                model->lowest_discharge_limit_a[h],
                model->discharge_limit_a[h]);
        }
    }
}
