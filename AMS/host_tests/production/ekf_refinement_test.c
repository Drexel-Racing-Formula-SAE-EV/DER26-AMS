/* Production EKF numerical/topology checks and native CPU scaling probe.
 * Native times are not Cortex-M7 WCET. No HAL or estimator algorithm mock.
 * Author: Mahad Faisal* (2026) */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include "logic/estimator/ams_soc_ekf.c"

static unsigned failures;
#define CHECK(x) do { if(!(x)){fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);failures++;} } while(0)
static void check_process_noise(void)
{
    const float dt_values[]={0.01f,0.05f,0.1f,0.2f,1.0f};
    for(unsigned k=0;k<10;k++)
    {
        const unsigned i=k/2u;
        const bool learn=(k%2u)!=0u; /* p_r0 grows only while the resistance is learned */
        ams_ekf_config_t cfg;ams_ekf_make_segment_config(&cfg,0);
        cfg.soc_init=0.6f;
        ams_ekf_instance_t inst;ams_ekf_init(&inst,&cfg);
        inst.step_count=AMS_EKF_ACQUISITION_STEPS;
        inst.p_r0=1.0e-5f; /* below its ceiling, which is the starting value */
        float before=inst.p_soc,before_r0=inst.p_r0;
        float before_vp=inst.p_vp1;
        float dt=dt_values[i];
        float f=1.0f+ams_p42a_neg_inv_tau1(inst.soc,25.0f)*dt;
        CHECK(ams_ekf_step_gated(&inst,0.0f,cfg.series_group_count*2.1f,
              25.0f,dt,learn,NULL));
        CHECK(inst.fault_flags & AMS_EKF_FAULT_INNOVATION_REJECT);
        CHECK(fabsf(inst.p_soc-(before+AMS_EKF_Q_SOC*dt/0.1f))<2.0e-9f);
        CHECK(fabsf(inst.p_r0-(before_r0+(learn?AMS_EKF_Q_R0*dt/0.1f:0.0f)))<2.0e-11f);
        CHECK(fabsf(inst.p_vp1-(f*f*before_vp+AMS_EKF_Q_VP1*dt/0.1f))<2.0e-9f);
        CHECK(inst.innov_idx==0u); /* rejected samples cannot adapt R */
    }
}
static void check_topology(void)
{
    ams_estimator_t est;ams_estimator_init_default(&est);
    CHECK(est.instance_count==AMS_PACK_SEGMENTS);
    CHECK(ams_estimator_configure_subsegments(&est));
    CHECK(est.instance_count==2*AMS_PACK_SEGMENTS);
    uint16_t seen[AMS_PACK_SEGMENTS]={0};unsigned total=0;
    for(unsigned i=0;i<2*AMS_PACK_SEGMENTS;i++)
    {
        ams_ekf_config_t *cfg=&est.inst[i].cfg;
        CHECK(cfg->first_series_group/15u==i/2u);
        CHECK((cfg->first_series_group+cfg->series_group_count-1u)/15u==i/2u);
        CHECK(cfg->series_group_count==7u || cfg->series_group_count==8u);
        for(unsigned k=0;k<cfg->series_group_count;k++)
        {
            unsigned group=cfg->first_series_group+k,seg=group/15u,bit=1u<<(group%15u);
            CHECK(!(seen[seg]&bit));seen[seg]|=bit;total++;
        }
    }
    CHECK(total==AMS_PACK_SERIES_CELLS);
    for(unsigned seg=0;seg<AMS_PACK_SEGMENTS;seg++) CHECK(seen[seg]==ams_observed_cell_mask(seg));
    est.instance_count=AMS_EKF_MAX_INSTANCES+1u;
    ams_estimator_refresh_summary(&est,AMS_ESTIMATOR_INPUT_HARDWARE,0);
    CHECK(est.fault_flags==AMS_EKF_FAULT_BAD_CONFIG);
    est.instance_count=0u;
    ams_estimator_refresh_summary(&est,AMS_ESTIMATOR_INPUT_HARDWARE,0);
    CHECK(est.fault_flags==AMS_EKF_FAULT_BAD_CONFIG);
}

static void check_aligned_current_and_missing_measurement(void)
{
    ams_ekf_config_t cfg;
    ams_ekf_make_segment_config(&cfg, 0u);
    cfg.soc_init = 0.6f;
    ams_ekf_instance_t inst;
    ams_ekf_init(&inst, &cfg);
    inst.acquisition.state = AMS_EKF_ACQ_COMPLETE;

    const float dt_s = 0.1f;
    const float interval_current_A = 30.0f;
    const float voltage_sample_current_A = 60.0f;
    const float cell_current_A = interval_current_A / cfg.parallel_cell_count;
    const float soc_delta = cell_current_A * dt_s / (3600.0f * cfg.cell_capacity_Ah);
    const float expected_soc = inst.soc - soc_delta;
    const float expected_vp1 = ams_p42a_inv_c1(inst.soc, 25.0f) * cell_current_A * dt_s;
    const float expected_vp2 = AMS_EKF_INV_C2 * cell_current_A * dt_s;
    const float terminal_V = cfg.series_group_count *
        (ams_p42a_ocv_v(expected_soc, 25.0f) - expected_vp1 - expected_vp2 -
         inst.r0_ohm * voltage_sample_current_A / cfg.parallel_cell_count);

    CHECK(ams_ekf_step_aligned(&inst, interval_current_A, voltage_sample_current_A,
                              terminal_V, 25.0f, dt_s, false, false, NULL));
    CHECK(fabsf(inst.soc - expected_soc) < 1.0e-6f);
    CHECK(fabsf(inst.vp1_V - expected_vp1) < 1.0e-6f);
    CHECK(fabsf(inst.innovation_V) < 1.0e-5f);
    CHECK(inst.last_i_pack_A == interval_current_A);
    CHECK(inst.last_voltage_sample_current_A == voltage_sample_current_A);

    const uint32_t step_count = inst.step_count;
    const uint8_t innovation_index = inst.innov_idx;
    const float prior_soc_variance = inst.p_soc;
    const float prior_r0 = inst.r0_ohm;
    for(unsigned missed = 0u; missed < 2u; missed++)
    {
        CHECK(ams_ekf_predict_without_measurement(&inst, interval_current_A, dt_s));
        CHECK(!inst.valid && (inst.fault_flags & AMS_EKF_FAULT_BAD_INPUT));
    }
    CHECK(fabsf(inst.soc - (expected_soc - 2.0f * soc_delta)) < 1.0e-6f);
    CHECK(inst.vp1_V > expected_vp1 && inst.vp2_V > expected_vp2);
    CHECK(inst.p_soc > prior_soc_variance && fabsf(inst.r0_ohm - prior_r0) < 1.0e-3f * prior_r0);
    CHECK(inst.step_count == step_count && inst.innov_idx == innovation_index);
    CHECK(inst.last_v_meas_V == terminal_V);
    CHECK(inst.last_voltage_sample_current_A == voltage_sample_current_A);

    const float soc_after_gap = inst.soc;
    CHECK(!ams_ekf_predict_without_measurement(&inst, NAN, dt_s));
    CHECK(inst.soc == soc_after_gap);
    CHECK(ams_ekf_step_aligned(&inst, interval_current_A, voltage_sample_current_A,
                              terminal_V, 25.0f, dt_s, false, false, NULL));
    CHECK(inst.valid && inst.step_count == step_count + 1u);
}

static void bench(unsigned count,bool acquisition)
{
    static ams_estimator_t est;
    if(count==AMS_PACK_SEGMENTS) CHECK(ams_estimator_configure_segments(&est));
    else CHECK(ams_estimator_configure_subsegments(&est));
    for(unsigned i=0;i<count;i++)
    {
        est.inst[i].soc=0.6f;est.inst[i].cfg.soc_init=0.6f;
    }
    const unsigned repeats=100000;
    clock_t start=clock();
    for(unsigned n=0;n<repeats;n++)
    {
        for(unsigned i=0;i<count;i++)
        {
            ams_ekf_instance_t *inst=&est.inst[i];
            float v=inst->cfg.series_group_count*ams_p42a_ocv_v(inst->soc,25.0f);
            bool ok=acquisition ? ams_ekf_step_acquiring_gated(inst,0,v,25,0.1f,NULL) :
                                  ams_ekf_step_gated(inst,0,v,25,0.1f,false,NULL);
            CHECK(ok && !(inst->fault_flags & AMS_EKF_FAULT_INNOVATION_REJECT));
        }
    }
    double sweep_us=(double)(clock()-start)*1.0e6/CLOCKS_PER_SEC/repeats;
    printf("NATIVE %u instances %s: %.3f us/sweep; %.3f us/instance\n",count,
           acquisition?"acquiring":"normal",sweep_us,sweep_us/count);
}
int main(void)
{
    check_process_noise();check_topology();
    check_aligned_current_and_missing_measurement();
    printf("Native sizeof: instance=%zu estimator=%zu acquisition=%zu bytes\n",
           sizeof(ams_ekf_instance_t),sizeof(ams_estimator_t),sizeof(ams_ekf_acquisition_t));
    if(getenv("EKF_SKIP_BENCHMARK")==NULL)
    {
        bench(AMS_PACK_SEGMENTS,false);bench(2*AMS_PACK_SEGMENTS,false);bench(AMS_PACK_SEGMENTS,true);bench(2*AMS_PACK_SEGMENTS,true);
    }
    if(failures)return 1;
    puts("PASS elapsed-time Q, rejected-input isolation, topology, current alignment and prediction through measurement gaps");
    return 0;
}
