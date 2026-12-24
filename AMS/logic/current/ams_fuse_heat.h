/*
 * ams_fuse_heat.h
 * Author: Mahad Faisal* (2026)
 *
 * New main-fuse heat model, watching only. It runs next to
 * ams_fuse_observer.c and shows its heat and limits in the CLI. Nothing may
 * use its limits yet: ams_fuse_observer.c stays in charge.
 *
 * All current heats the fuse, as current squared, in four stages that heat and
 * cool at different speeds. 100% is the heat of a steady 80 A, the rating.
 * See docs/FUSE_HEAT_MODEL.md.
 */
#ifndef INC_CURRENT_AMS_FUSE_HEAT_H_
#define INC_CURRENT_AMS_FUSE_HEAT_H_

#include <stdbool.h>
#include <stdint.h>

#include "logic/power_limit/ams_sop.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AMS_FUSE_HEAT_STAGES 4u

typedef struct
{
    float tau_s;            /* cooling time */
    float weight_per_a2;    /* steady heat per A^2, where 1.0 melts the fuse */
} ams_fuse_heat_stage_t;

typedef struct
{
    float rms_a;            /* RMS pack current since the last reading */
    float uncertainty_a;
    float hottest_cell_c;
    uint32_t tick_ms;       /* end of the reading, or now if there is none */
    bool current_valid;
    bool temperature_valid;
} ams_fuse_heat_input_t;

/* All zero until the first good reading. */
typedef struct
{
    float stage[AMS_FUSE_HEAT_STAGES];  /* 1.0 in total melts the fuse */
    float rms_a;                        /* last good reading */
    float uncertainty_a;
    float hottest_cell_c;
    uint32_t tick_ms;
    uint32_t bad_ms;                    /* time since the last good current */
    uint32_t restart_count;             /* gaps and long runs of bad readings */

    /* Results. Limits are positive and 0 A while readings are bad. */
    float heat;                         /* 1.0 = heat of a steady 80 A */
    float peak_heat;                    /* highest since power-on */
    float discharge_limit_a[AMS_SOP_HORIZONS];
    float charge_limit_a[AMS_SOP_HORIZONS];
    float lowest_discharge_limit_a[AMS_SOP_HORIZONS]; /* with good readings */
    bool started;
    bool valid;
} ams_fuse_heat_t;

const ams_fuse_heat_stage_t *ams_fuse_heat_stages(void);

/* Heat of one stage, on the same scale as `heat`. */
float ams_fuse_heat_stage_share(const ams_fuse_heat_t *model, uint8_t stage);

/* Call once per reading, and with both valid flags false when none arrived. */
void ams_fuse_heat_update(ams_fuse_heat_t *model,
                          const ams_sop_config_t *sop_cfg,
                          const ams_fuse_heat_input_t *input);

#ifdef __cplusplus
}
#endif

#endif /* INC_CURRENT_AMS_FUSE_HEAT_H_ */
