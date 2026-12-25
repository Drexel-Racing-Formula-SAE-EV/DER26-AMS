/*
 * can_messages_test.c
 * Author: Mahad Faisal* (2026)
 * can/messages.toml against the sender of the AMS: random state into the real send
 * functions, and every field has to come back out of the bytes.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app/can/can_frames_internal.h"
#include "logic/power_limit/ams_power_can.h"
#include "logic/power_limit/ams_power_strategy.h"
#include "shared/can/ams_ecu_messages.h"

#define SAME(a, b) do { if((a) != (b)) { printf("%s:%d: %s is not %s\n", __FILE__, __LINE__, #a, #b); exit(1); } } while(0)

static uint32_t state = 1u;
static uint32_t rnd(void) { state ^= state << 13; state ^= state >> 17; state ^= state << 5; return state; }
static float some(float low, float high) { return low + (high - low) * (float)(rnd() % 10001u) / 10000.0f; }

static app_data_t app;
static uint8_t sent[16][8];
static uint32_t tick = 100000u;

uint32_t osKernelGetTickCount(void) { return tick; }
uint32_t HAL_GetTick(void) { return tick; }
void vPortEnterCritical(void) {}
void vPortExitCritical(void) {}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef *hcan) { (void)hcan; return 3u; }
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *hcan, const CAN_TxHeaderTypeDef *header, const uint8_t data[], uint32_t *mailbox)
{
    (void)hcan; (void)mailbox;
    SAME(header->IDE, CAN_ID_STD); SAME(header->DLC, 8u);
    SAME(header->StdId >= 0x680u && header->StdId < 0x690u, true);
    memcpy(sent[header->StdId - 0x680u], data, 8u);
    return HAL_OK;
}
HAL_StatusTypeDef canbus_tx_build_append(canbus_device_t *dev, uint32_t ide, uint32_t id, const uint8_t payload[8])
{
    (void)dev; (void)ide; (void)id; (void)payload;
    return HAL_ERROR;
}

/* The same bytes again, and the fields in m. */
#define READ(name, ID, m) can_##name##_t m; { uint8_t back[8]; can_##name##_unpack(sent[(ID) - 0x680u], &m); \
    can_##name##_pack(&m, back); SAME(memcmp(back, sent[(ID) - 0x680u], 8u), 0); }

static void summary(void)
{
    can_measurement_view_t v;
    for(size_t i = 0u; i < sizeof(v); i++) ((uint8_t *)&v)[i] = (uint8_t)rnd();
    v.snapshot = NULL;
    v.voltage_valid = rnd() & 1u; v.temperature_valid = rnd() & 1u; v.current_valid = rnd() & 1u;
    v.pack_voltage_V = some(-5.0f, 400.0f); v.current_A = some(-500.0f, 500.0f);
    volatile bool *const flag[] = { &app.bms_output_inhibit, &app.hard_fault, &app.soft_fault, &app.canbus_fault, &app.voltage_fault,
        &app.temp_fault, &app.current_fault, &app.charger_fault, &app.adbms_diag_fault, &app.task_heartbeat_fault, &app.logger_heartbeat_fault,
        &app.temp_warning, &app.temp_fan_max, &app.temp_charge_stop, &app.temp_overtemp_pending, &app.overtemp_fault,
        &app.severe_overtemp_fault, &app.fan_fault, &app.temp_read_fault };
    for(size_t i = 0u; i < sizeof(flag) / sizeof(flag[0]); i++) *flag[i] = rnd() & 1u;
    app.bms_state = rnd() & 1u;
    app.state = (state_t)(rnd() % 5u);
    app.voltage_fault_reason = rnd() % 8u; app.temp_fault_reason = rnd() % 8u; app.current_fault_reason = rnd() % 8u;
    app.current_sample_tick = tick - rnd() % 200u; app.current_sample_sequence = rnd();
    const uint8_t sequence = (uint8_t)rnd();
    SAME(send_ecu_compact_telemetry(&app.board.canbus, &app, &v, sequence), HAL_OK);

    READ(status, CAN_ID_STATUS, s)
    SAME(s.version, 1u); SAME(s.sequence, sequence); SAME(s.state, (uint8_t)app.state);
    SAME(s.bms_ok, app.bms_state); SAME(s.bms_inhibited, app.bms_output_inhibit); SAME(s.hard_fault, app.hard_fault);
    SAME(s.soft_fault, app.soft_fault); SAME(s.voltage_valid, v.voltage_valid); SAME(s.current_valid, v.current_valid);
    SAME(s.temp_valid, v.temperature_valid); SAME(s.can_fault, app.canbus_fault); SAME(s.voltage_fault, app.voltage_fault);
    SAME(s.temp_fault, app.temp_fault); SAME(s.current_fault, app.current_fault); SAME(s.charger_fault, app.charger_fault);
    SAME(s.adbms_diag_fault, app.adbms_diag_fault); SAME(s.task_heartbeat_fault, app.task_heartbeat_fault);
    SAME(s.log_heartbeat_fault, app.logger_heartbeat_fault); SAME(s.voltage_reason, (uint8_t)app.voltage_fault_reason);
    SAME(s.temp_reason, (uint8_t)app.temp_fault_reason); SAME(s.current_reason, (uint8_t)app.current_fault_reason);

    READ(electrical, CAN_ID_ELECTRICAL, e)
    SAME(e.pack_voltage, sat_u16_scaled(v.pack_voltage_V, 10.0f)); SAME(e.pack_current, sat_i16_scaled(v.current_A, 10.0f));
    SAME(e.min_cell, v.min_cell_mv); SAME(e.max_cell, v.max_cell_mv);

    READ(thermal, CAN_ID_THERMAL, t)
    SAME(t.max_temp, v.temperature_valid ? v.max_temp_deci_c : INT16_MIN); SAME(t.min_temp, v.temperature_valid ? v.min_temp_deci_c : INT16_MIN);
    SAME(t.avg_temp, v.temperature_valid ? v.avg_temp_deci_c : INT16_MIN); SAME(t.temp_warning, app.temp_warning);
    SAME(t.fan_max, app.temp_fan_max); SAME(t.charge_stop, app.temp_charge_stop); SAME(t.overtemp_pending, app.temp_overtemp_pending);
    SAME(t.overtemp, app.overtemp_fault); SAME(t.severe_overtemp, app.severe_overtemp_fault); SAME(t.fan_fault, app.fan_fault);
    SAME(t.temp_read_fault, app.temp_read_fault || !v.temperature_valid);

    READ(health, CAN_ID_HEALTH, h)
    SAME(h.max_cell_segment, v.max_cell_seg); SAME(h.max_cell_index, v.max_cell_index); SAME(h.min_cell_segment, v.min_cell_seg);
    SAME(h.min_cell_index, v.min_cell_index); SAME(h.max_temp_segment, v.max_temp_seg); SAME(h.max_temp_index, v.max_temp_index);
    SAME(h.usable_cells, sat_u8_u32(v.usable_cell_count)); SAME(h.usable_temps, sat_u8_u32(v.usable_temp_count));

    READ(current_source, CAN_ID_CURRENT_SOURCE, c)
    const bool good = v.current_valid && ((tick - app.current_sample_tick) <= AMS_CURRENT_WINDOW_MAX_SAMPLE_AGE_MS);
    SAME(c.source, good); SAME(c.quality, good); SAME(c.boundary, good); SAME(c.epoch, 1u);
    SAME(c.sequence, good ? (uint16_t)app.current_sample_sequence : 0u); SAME(c.sample_age, good ? tick - app.current_sample_tick : 0u);
}

static void check_limit(uint16_t id, const can_discharge_limit_t *m)
{
    ams_power_can_limit_t l;
    SAME(ams_power_can_decode_limit(id, sent[id - 0x680u], &l), true);
    SAME(m->version, AMS_POWER_CAN_PROTOCOL_VERSION); SAME(m->counter, l.counter);
    SAME((float)m->current / 10.0f, l.current_limit_a); SAME((float)m->power * 10.0f, l.power_limit_w);
    SAME(m->binding, l.binding); SAME(m->segment, l.limiting_segment);
    SAME(m->valid, (l.flags & AMS_POWER_CAN_FLAG_VALID) != 0u); SAME(m->authority_valid, (l.flags & AMS_POWER_CAN_FLAG_AUTHORITY_VALID) != 0u);
    SAME(m->capacity_prior, (l.flags & AMS_POWER_CAN_FLAG_CAPACITY_PRIOR) != 0u); SAME(m->resistance_prior, (l.flags & AMS_POWER_CAN_FLAG_RESISTANCE_PRIOR) != 0u);
    SAME(m->ambient_proxy, (l.flags & AMS_POWER_CAN_FLAG_AMBIENT_PROXY) != 0u); SAME(m->slewed, (l.flags & AMS_POWER_CAN_FLAG_SLEWED) != 0u);
    SAME(m->direction_inhibit, (l.flags & AMS_POWER_CAN_FLAG_DIRECTION_INHIBIT) != 0u); SAME(m->fallback, (l.flags & AMS_POWER_CAN_FLAG_FALLBACK) != 0u);
}

static void power(void)
{
    ams_power_can_snapshot_t *p = &app.power_can_snapshot;
    for(size_t i = 0u; i < sizeof(*p); i++) ((uint8_t *)p)[i] = (uint8_t)rnd();
    p->measurement_timestamp_ms = p->solve_timestamp_ms = tick - rnd() % 50u;
    p->valid = p->authority_valid = rnd() % 8u != 0u;
    p->reason_flags &= rnd() & rnd();
    for(int i = 0; i < 4; i++)
    {
        p->discharge_current_a[i] = some(0.0f, 300.0f); p->charge_current_a[i] = -some(0.0f, 100.0f);
        p->discharge_binding[i] %= 16u; p->charge_binding[i] %= 16u; p->discharge_limiting_segment[i] %= 6u; p->charge_limiting_segment[i] %= 6u;
    }
    p->discharge_power_w_1s = some(0.0f, 80000.0f); p->charge_power_w_1s = some(0.0f, 30000.0f);
    p->capacity_soh = some(0.0f, 1.1f); p->capacity_soh_lower = some(0.0f, 1.0f); p->resistance_growth_upper = some(0.0f, 3.0f);
    p->fuse_utilization = some(0.0f, 2.0f); p->minimum_core_temp_c = some(-40.0f, 90.0f); p->thermal_energy_to_target_wh = some(0.0f, 900.0f);
    p->mission_profile %= (uint8_t)(AMS_MISSION_LIMP_HOME + 1u);
    const uint8_t sequence = (uint8_t)rnd();
    SAME(send_ecu_power_bundle(&app.board.canbus, &app, sequence, tick), HAL_OK);

    READ(discharge_limit, CAN_ID_DISCHARGE_LIMIT, dis)
    READ(charge_limit, CAN_ID_CHARGE_LIMIT, chg)
    SAME(dis.counter, sequence & 15u);
    check_limit(CAN_ID_DISCHARGE_LIMIT, &dis); check_limit(CAN_ID_CHARGE_LIMIT, &chg);

    READ(health_estimate, CAN_ID_HEALTH_ESTIMATE, h)
    ams_power_can_soh_t soh;
    SAME(ams_power_can_decode_soh(sent[6], &soh), true);
    SAME(h.counter, soh.counter); SAME((float)h.capacity / 100.0f, soh.capacity_soh); SAME((float)h.capacity_lower / 100.0f, soh.capacity_soh_lower);
    SAME((float)h.resistance_growth / 100.0f, soh.resistance_growth_upper); SAME((float)h.combined / 100.0f, soh.combined_soh);
    SAME(h.capacity_valid, soh.capacity_valid); SAME(h.resistance_valid, soh.resistance_valid);
    SAME(h.capacity_confidence, soh.capacity_confidence_pct); SAME(h.resistance_confidence, soh.resistance_confidence_pct);

    READ(envelope, CAN_ID_ENVELOPE, e)
    ams_power_can_envelope_t env;
    SAME(ams_power_can_decode_envelope(sent[7], &env), true);
    SAME(e.counter, env.counter);
    SAME(e.discharge_100ms, env.discharge_constant_current_a[0]); SAME(e.discharge_10s, env.discharge_constant_current_a[1]); SAME(e.discharge_30s, env.discharge_constant_current_a[2]);
    SAME(e.charge_100ms, env.charge_constant_current_a[0]); SAME(e.charge_10s, env.charge_constant_current_a[1]); SAME(e.charge_30s, env.charge_constant_current_a[2]);

    READ(strategy, CAN_ID_STRATEGY, s)
    ams_power_can_strategy_t str;
    SAME(ams_power_can_decode_strategy(sent[9], &str), true);
    SAME(s.counter, str.counter); SAME(s.mission_profile, str.mission_profile); SAME(s.mission_horizon, str.mission_horizon_index);
    SAME(s.thermal_ready, str.thermal_ready); SAME(s.fuse_authority_valid, str.fuse_authority_valid); SAME(s.limp, str.limp_latched);
    SAME(s.mission_fallback, str.request_fallback); SAME((float)s.fuse_use / 100.0f, str.fuse_utilization);
    SAME((float)s.min_core_temp - 40.0f, str.minimum_core_temp_c); SAME((float)s.energy_to_target / 10.0f, str.thermal_energy_to_target_wh);
    SAME(s.r0_progress, str.r0_bootstrap_progress_pct);

    READ(bindings, CAN_ID_BINDINGS, b)
    ams_power_can_bindings_t bin;
    SAME(ams_power_can_decode_bindings(sent[10], &bin), true);
    SAME(b.counter, bin.counter);
    SAME(b.discharge_100ms, bin.discharge_binding[0]); SAME(b.discharge_10s, bin.discharge_binding[1]); SAME(b.discharge_30s, bin.discharge_binding[2]);
    SAME(b.charge_100ms, bin.charge_binding[0]); SAME(b.charge_10s, bin.charge_binding[1]); SAME(b.charge_30s, bin.charge_binding[2]);
    SAME(b.discharge_segment_100ms, bin.discharge_limiting_segment[0]); SAME(b.discharge_segment_10s, bin.discharge_limiting_segment[1]);
    SAME(b.discharge_segment_30s, bin.discharge_limiting_segment[2]); SAME(b.charge_segment_100ms, bin.charge_limiting_segment[0]);
    SAME(b.charge_segment_10s, bin.charge_limiting_segment[1]); SAME(b.charge_segment_30s, bin.charge_limiting_segment[2]);

    uint8_t own[8];
    const can_mission_request_t m = { .version = AMS_MISSION_PROTOCOL_VERSION, .counter = sequence & 15u, .profile = p->mission_profile, .stationary = rnd() & 1u };
    can_mission_request_pack(&m, sent[8]);
    ams_mission_request_encode((ams_mission_profile_t)m.profile, m.counter, m.stationary, own);
    SAME(memcmp(own, sent[8], 8u), 0);
}

int main(void)
{
    for(int i = 0; i < 200000; i++) { tick += 100u; summary(); power(); }
    printf("CAN description: 200000 random messages of each kind from the AMS read back the same\n");
    return 0;
}
