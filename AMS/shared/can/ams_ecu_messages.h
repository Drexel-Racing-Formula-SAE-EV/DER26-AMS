/* Written by Tools/can_messages.py from can/messages.toml. Do not change it here.
 *
 * One struct for each message, with the raw numbers of the message. _pack writes the
 * eight bytes, unused bits are 0. _unpack reads them and checks nothing.
 */
#ifndef AMS_ECU_MESSAGES_H
#define AMS_ECU_MESSAGES_H

#include <stdbool.h>
#include <stdint.h>

/* CRC-8 SAE J1850 over the id and bytes 0 to 6 */
static inline uint8_t can_checksum(uint16_t id, const uint8_t d[8])
{
    uint8_t crc = 0xFFu;
    for(int i = -2; i < 7; i++)
    {
        crc ^= (i == -2) ? (uint8_t)(id >> 8) : ((i == -1) ? (uint8_t)id : d[i]);
        for(int bit = 0; bit < 8; bit++) crc = (uint8_t)((crc << 1) ^ (((crc & 0x80u) != 0u) ? 0x1Du : 0u));
    }
    return (uint8_t)(crc ^ 0xFFu);
}

/* 0x680, from the AMS, every 100 ms: a repeated sequence does not count as new */
#define CAN_ID_STATUS 0x680u
typedef struct
{
    uint8_t version;                  /* 1 */
    uint8_t sequence;                 /* +1 for each group 0x680 to 0x68B */
    uint8_t state;                    /* app_state_t of the AMS */
    bool bms_ok;
    bool bms_inhibited;
    bool hard_fault;
    bool soft_fault;
    bool voltage_valid;
    bool current_valid;               /* for 0x681 and 0x68C */
    bool temp_valid;
    bool can_fault;
    bool voltage_fault;
    bool temp_fault;
    bool current_fault;
    bool charger_fault;
    bool adbms_diag_fault;
    bool task_heartbeat_fault;
    bool log_heartbeat_fault;
    uint8_t voltage_reason;           /* voltage_fault_reason_t */
    uint8_t temp_reason;              /* temp_fault_reason_t */
    uint8_t current_reason;           /* current_fault_reason_t */
} can_status_t;

static inline void can_status_pack(const can_status_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)m->version;
    d[1] = (uint8_t)m->sequence;
    d[2] = (uint8_t)m->state;
    d[3] = (uint8_t)((m->bms_ok ? 0x01u : 0u) |
                     (m->bms_inhibited ? 0x02u : 0u) |
                     (m->hard_fault ? 0x04u : 0u) |
                     (m->soft_fault ? 0x08u : 0u) |
                     (m->voltage_valid ? 0x10u : 0u) |
                     (m->current_valid ? 0x20u : 0u) |
                     (m->temp_valid ? 0x40u : 0u) |
                     (m->can_fault ? 0x80u : 0u));
    d[4] = (uint8_t)((m->voltage_fault ? 0x01u : 0u) |
                     (m->temp_fault ? 0x02u : 0u) |
                     (m->current_fault ? 0x04u : 0u) |
                     (m->charger_fault ? 0x10u : 0u) |
                     (m->adbms_diag_fault ? 0x20u : 0u) |
                     (m->task_heartbeat_fault ? 0x40u : 0u) |
                     (m->log_heartbeat_fault ? 0x80u : 0u));
    d[5] = (uint8_t)m->voltage_reason;
    d[6] = (uint8_t)m->temp_reason;
    d[7] = (uint8_t)m->current_reason;
}

static inline void can_status_unpack(const uint8_t d[8], can_status_t *m)
{
    m->version = d[0];
    m->sequence = d[1];
    m->state = d[2];
    m->bms_ok = (d[3] & 0x01u) != 0u;
    m->bms_inhibited = (d[3] & 0x02u) != 0u;
    m->hard_fault = (d[3] & 0x04u) != 0u;
    m->soft_fault = (d[3] & 0x08u) != 0u;
    m->voltage_valid = (d[3] & 0x10u) != 0u;
    m->current_valid = (d[3] & 0x20u) != 0u;
    m->temp_valid = (d[3] & 0x40u) != 0u;
    m->can_fault = (d[3] & 0x80u) != 0u;
    m->voltage_fault = (d[4] & 0x01u) != 0u;
    m->temp_fault = (d[4] & 0x02u) != 0u;
    m->current_fault = (d[4] & 0x04u) != 0u;
    m->charger_fault = (d[4] & 0x10u) != 0u;
    m->adbms_diag_fault = (d[4] & 0x20u) != 0u;
    m->task_heartbeat_fault = (d[4] & 0x40u) != 0u;
    m->log_heartbeat_fault = (d[4] & 0x80u) != 0u;
    m->voltage_reason = d[5];
    m->temp_reason = d[6];
    m->current_reason = d[7];
}

/* 0x681, from the AMS, every 100 ms: the measured current limit of the ECU uses it for 400 ms at most */
#define CAN_ID_ELECTRICAL 0x681u
typedef struct
{
    uint16_t pack_voltage;            /* 0.1 V */
    int16_t pack_current;             /* 0.1 A, average of 100 ms, discharge is positive */
    uint16_t min_cell;                /* mV */
    uint16_t max_cell;                /* mV */
} can_electrical_t;

static inline void can_electrical_pack(const can_electrical_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->pack_voltage >> 8);
    d[1] = (uint8_t)m->pack_voltage;
    d[2] = (uint8_t)((uint16_t)m->pack_current >> 8);
    d[3] = (uint8_t)m->pack_current;
    d[4] = (uint8_t)((uint16_t)m->min_cell >> 8);
    d[5] = (uint8_t)m->min_cell;
    d[6] = (uint8_t)((uint16_t)m->max_cell >> 8);
    d[7] = (uint8_t)m->max_cell;
}

static inline void can_electrical_unpack(const uint8_t d[8], can_electrical_t *m)
{
    m->pack_voltage = (uint16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->pack_current = (int16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->min_cell = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->max_cell = (uint16_t)(((uint16_t)d[6] << 8) | d[7]);
}

/* 0x682, from the AMS, every 100 ms: temperatures are -32768 when they are not valid */
#define CAN_ID_THERMAL 0x682u
typedef struct
{
    int16_t max_temp;                 /* 0.1 C */
    int16_t min_temp;                 /* 0.1 C */
    int16_t avg_temp;                 /* 0.1 C */
    uint8_t max_fan;                  /* % */
    bool temp_warning;
    bool fan_max;
    bool charge_stop;
    bool overtemp_pending;
    bool overtemp;
    bool severe_overtemp;
    bool fan_fault;
    bool temp_read_fault;             /* or the temperatures are not valid */
} can_thermal_t;

static inline void can_thermal_pack(const can_thermal_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->max_temp >> 8);
    d[1] = (uint8_t)m->max_temp;
    d[2] = (uint8_t)((uint16_t)m->min_temp >> 8);
    d[3] = (uint8_t)m->min_temp;
    d[4] = (uint8_t)((uint16_t)m->avg_temp >> 8);
    d[5] = (uint8_t)m->avg_temp;
    d[6] = (uint8_t)m->max_fan;
    d[7] = (uint8_t)((m->temp_warning ? 0x01u : 0u) |
                     (m->fan_max ? 0x02u : 0u) |
                     (m->charge_stop ? 0x04u : 0u) |
                     (m->overtemp_pending ? 0x08u : 0u) |
                     (m->overtemp ? 0x10u : 0u) |
                     (m->severe_overtemp ? 0x20u : 0u) |
                     (m->fan_fault ? 0x40u : 0u) |
                     (m->temp_read_fault ? 0x80u : 0u));
}

static inline void can_thermal_unpack(const uint8_t d[8], can_thermal_t *m)
{
    m->max_temp = (int16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->min_temp = (int16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->avg_temp = (int16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->max_fan = d[6];
    m->temp_warning = (d[7] & 0x01u) != 0u;
    m->fan_max = (d[7] & 0x02u) != 0u;
    m->charge_stop = (d[7] & 0x04u) != 0u;
    m->overtemp_pending = (d[7] & 0x08u) != 0u;
    m->overtemp = (d[7] & 0x10u) != 0u;
    m->severe_overtemp = (d[7] & 0x20u) != 0u;
    m->fan_fault = (d[7] & 0x40u) != 0u;
    m->temp_read_fault = (d[7] & 0x80u) != 0u;
}

/* 0x683, from the AMS, every 100 ms: where the highest and lowest cell and the hottest sensor are, counted from 0 */
#define CAN_ID_HEALTH 0x683u
typedef struct
{
    uint8_t max_cell_segment;
    uint8_t max_cell_index;
    uint8_t min_cell_segment;
    uint8_t min_cell_index;
    uint8_t max_temp_segment;
    uint8_t max_temp_index;
    uint8_t usable_cells;
    uint8_t usable_temps;
} can_health_t;

static inline void can_health_pack(const can_health_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)m->max_cell_segment;
    d[1] = (uint8_t)m->max_cell_index;
    d[2] = (uint8_t)m->min_cell_segment;
    d[3] = (uint8_t)m->min_cell_index;
    d[4] = (uint8_t)m->max_temp_segment;
    d[5] = (uint8_t)m->max_temp_index;
    d[6] = (uint8_t)m->usable_cells;
    d[7] = (uint8_t)m->usable_temps;
}

static inline void can_health_unpack(const uint8_t d[8], can_health_t *m)
{
    m->max_cell_segment = d[0];
    m->max_cell_index = d[1];
    m->min_cell_segment = d[2];
    m->min_cell_index = d[3];
    m->max_temp_segment = d[4];
    m->max_temp_index = d[5];
    m->usable_cells = d[6];
    m->usable_temps = d[7];
}

/* 0x684, from the AMS, every 100 ms: 0x684 to 0x687 count only together, with the same counter */
#define CAN_ID_DISCHARGE_LIMIT 0x684u
typedef struct
{
    uint8_t version;                  /* 2 */
    uint8_t counter;
    bool valid;
    bool authority_valid;
    bool capacity_prior;
    bool resistance_prior;
    bool ambient_proxy;
    bool slewed;
    bool direction_inhibit;
    bool fallback;
    uint16_t current;                 /* 0.1 A */
    uint16_t power;                   /* 10 W */
    uint8_t binding;                  /* ams_sop_binding_t: what limits */
    uint8_t segment;                  /* 15 = none */
} can_discharge_limit_t;

static inline void can_discharge_limit_pack(const can_discharge_limit_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)(((m->version & 0xFu) << 4) |
                     ((m->counter & 0xFu)));
    d[1] = (uint8_t)((m->valid ? 0x01u : 0u) |
                     (m->authority_valid ? 0x02u : 0u) |
                     (m->capacity_prior ? 0x04u : 0u) |
                     (m->resistance_prior ? 0x08u : 0u) |
                     (m->ambient_proxy ? 0x10u : 0u) |
                     (m->slewed ? 0x20u : 0u) |
                     (m->direction_inhibit ? 0x40u : 0u) |
                     (m->fallback ? 0x80u : 0u));
    d[2] = (uint8_t)((uint16_t)m->current >> 8);
    d[3] = (uint8_t)m->current;
    d[4] = (uint8_t)((uint16_t)m->power >> 8);
    d[5] = (uint8_t)m->power;
    d[6] = (uint8_t)(((m->binding & 0xFu) << 4) |
                     ((m->segment & 0xFu)));
    d[7] = can_checksum(CAN_ID_DISCHARGE_LIMIT, d);
}

static inline void can_discharge_limit_unpack(const uint8_t d[8], can_discharge_limit_t *m)
{
    m->version = (d[0] >> 4) & 0xFu;
    m->counter = (d[0]) & 0xFu;
    m->valid = (d[1] & 0x01u) != 0u;
    m->authority_valid = (d[1] & 0x02u) != 0u;
    m->capacity_prior = (d[1] & 0x04u) != 0u;
    m->resistance_prior = (d[1] & 0x08u) != 0u;
    m->ambient_proxy = (d[1] & 0x10u) != 0u;
    m->slewed = (d[1] & 0x20u) != 0u;
    m->direction_inhibit = (d[1] & 0x40u) != 0u;
    m->fallback = (d[1] & 0x80u) != 0u;
    m->current = (uint16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->power = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->binding = (d[6] >> 4) & 0xFu;
    m->segment = (d[6]) & 0xFu;
}

/* 0x685, from the AMS, every 100 ms */
#define CAN_ID_CHARGE_LIMIT 0x685u
typedef can_discharge_limit_t can_charge_limit_t;

static inline void can_charge_limit_pack(const can_charge_limit_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)(((m->version & 0xFu) << 4) |
                     ((m->counter & 0xFu)));
    d[1] = (uint8_t)((m->valid ? 0x01u : 0u) |
                     (m->authority_valid ? 0x02u : 0u) |
                     (m->capacity_prior ? 0x04u : 0u) |
                     (m->resistance_prior ? 0x08u : 0u) |
                     (m->ambient_proxy ? 0x10u : 0u) |
                     (m->slewed ? 0x20u : 0u) |
                     (m->direction_inhibit ? 0x40u : 0u) |
                     (m->fallback ? 0x80u : 0u));
    d[2] = (uint8_t)((uint16_t)m->current >> 8);
    d[3] = (uint8_t)m->current;
    d[4] = (uint8_t)((uint16_t)m->power >> 8);
    d[5] = (uint8_t)m->power;
    d[6] = (uint8_t)(((m->binding & 0xFu) << 4) |
                     ((m->segment & 0xFu)));
    d[7] = can_checksum(CAN_ID_CHARGE_LIMIT, d);
}

static inline void can_charge_limit_unpack(const uint8_t d[8], can_charge_limit_t *m)
{
    m->version = (d[0] >> 4) & 0xFu;
    m->counter = (d[0]) & 0xFu;
    m->valid = (d[1] & 0x01u) != 0u;
    m->authority_valid = (d[1] & 0x02u) != 0u;
    m->capacity_prior = (d[1] & 0x04u) != 0u;
    m->resistance_prior = (d[1] & 0x08u) != 0u;
    m->ambient_proxy = (d[1] & 0x10u) != 0u;
    m->slewed = (d[1] & 0x20u) != 0u;
    m->direction_inhibit = (d[1] & 0x40u) != 0u;
    m->fallback = (d[1] & 0x80u) != 0u;
    m->current = (uint16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->power = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->binding = (d[6] >> 4) & 0xFu;
    m->segment = (d[6]) & 0xFu;
}

/* 0x686, from the AMS, every 100 ms */
#define CAN_ID_HEALTH_ESTIMATE 0x686u
typedef struct
{
    uint8_t version;
    uint8_t counter;
    uint8_t capacity;                 /* % */
    uint8_t capacity_lower;           /* % */
    uint8_t resistance_growth;        /* 0.01, upper bound, 1 = new */
    uint8_t combined;                 /* % */
    bool capacity_valid;
    uint8_t capacity_confidence;      /* % */
    bool resistance_valid;
    uint8_t resistance_confidence;    /* % */
} can_health_estimate_t;

static inline void can_health_estimate_pack(const can_health_estimate_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)(((m->version & 0xFu) << 4) |
                     ((m->counter & 0xFu)));
    d[1] = (uint8_t)m->capacity;
    d[2] = (uint8_t)m->capacity_lower;
    d[3] = (uint8_t)m->resistance_growth;
    d[4] = (uint8_t)m->combined;
    d[5] = (uint8_t)((m->capacity_valid ? 0x80u : 0u) |
                     ((m->capacity_confidence & 0x7Fu)));
    d[6] = (uint8_t)((m->resistance_valid ? 0x80u : 0u) |
                     ((m->resistance_confidence & 0x7Fu)));
    d[7] = can_checksum(CAN_ID_HEALTH_ESTIMATE, d);
}

static inline void can_health_estimate_unpack(const uint8_t d[8], can_health_estimate_t *m)
{
    m->version = (d[0] >> 4) & 0xFu;
    m->counter = (d[0]) & 0xFu;
    m->capacity = d[1];
    m->capacity_lower = d[2];
    m->resistance_growth = d[3];
    m->combined = d[4];
    m->capacity_valid = (d[5] & 0x80u) != 0u;
    m->capacity_confidence = (d[5]) & 0x7Fu;
    m->resistance_valid = (d[6] & 0x80u) != 0u;
    m->resistance_confidence = (d[6]) & 0x7Fu;
}

/* 0x687, from the AMS, every 100 ms: constant current that is possible for 0.1, 10 and 30 s */
#define CAN_ID_ENVELOPE 0x687u
typedef struct
{
    uint8_t version;
    uint8_t counter;
    uint8_t discharge_100ms;          /* A */
    uint8_t discharge_10s;            /* A */
    uint8_t discharge_30s;            /* A */
    uint8_t charge_100ms;             /* A */
    uint8_t charge_10s;               /* A */
    uint8_t charge_30s;               /* A */
} can_envelope_t;

static inline void can_envelope_pack(const can_envelope_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)(((m->version & 0xFu) << 4) |
                     ((m->counter & 0xFu)));
    d[1] = (uint8_t)m->discharge_100ms;
    d[2] = (uint8_t)m->discharge_10s;
    d[3] = (uint8_t)m->discharge_30s;
    d[4] = (uint8_t)m->charge_100ms;
    d[5] = (uint8_t)m->charge_10s;
    d[6] = (uint8_t)m->charge_30s;
    d[7] = can_checksum(CAN_ID_ENVELOPE, d);
}

static inline void can_envelope_unpack(const uint8_t d[8], can_envelope_t *m)
{
    m->version = (d[0] >> 4) & 0xFu;
    m->counter = (d[0]) & 0xFu;
    m->discharge_100ms = d[1];
    m->discharge_10s = d[2];
    m->discharge_30s = d[3];
    m->charge_100ms = d[4];
    m->charge_10s = d[5];
    m->charge_30s = d[6];
}

/* 0x688, from the ECU: the AMS can read it, the ECU does not send it today */
#define CAN_ID_MISSION_REQUEST 0x688u
typedef struct
{
    uint8_t version;                  /* 1 */
    uint8_t counter;
    uint8_t profile;                  /* ams_mission_profile_t */
    bool stationary;
} can_mission_request_t;

static inline void can_mission_request_pack(const can_mission_request_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)(((m->version & 0xFu) << 4) |
                     ((m->counter & 0xFu)));
    d[1] = (uint8_t)m->profile;
    d[2] = (uint8_t)((m->stationary ? 0x01u : 0u));
    d[3] = 0u;
    d[4] = 0u;
    d[5] = 0u;
    d[6] = 0u;
    d[7] = can_checksum(CAN_ID_MISSION_REQUEST, d);
}

static inline void can_mission_request_unpack(const uint8_t d[8], can_mission_request_t *m)
{
    m->version = (d[0] >> 4) & 0xFu;
    m->counter = (d[0]) & 0xFu;
    m->profile = d[1];
    m->stationary = (d[2] & 0x01u) != 0u;
}

/* 0x689, from the AMS, every 100 ms: information only */
#define CAN_ID_STRATEGY 0x689u
typedef struct
{
    uint8_t version;
    uint8_t counter;
    uint8_t mission_profile;
    uint8_t mission_horizon;
    bool thermal_ready;
    bool fuse_authority_valid;
    bool limp;
    bool mission_fallback;
    uint8_t fuse_use;                 /* % */
    uint8_t min_core_temp;            /* C, offset -40 */
    uint16_t energy_to_target;        /* 0.1 Wh */
    uint8_t r0_progress;              /* % */
} can_strategy_t;

static inline void can_strategy_pack(const can_strategy_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)(((m->version & 0xFu) << 4) |
                     ((m->counter & 0xFu)));
    d[1] = (uint8_t)(((m->mission_profile & 0x3u)) |
                     ((m->mission_horizon & 0x3u) << 2) |
                     (m->thermal_ready ? 0x10u : 0u) |
                     (m->fuse_authority_valid ? 0x20u : 0u) |
                     (m->limp ? 0x40u : 0u) |
                     (m->mission_fallback ? 0x80u : 0u));
    d[2] = (uint8_t)m->fuse_use;
    d[3] = (uint8_t)m->min_core_temp;
    d[4] = (uint8_t)((uint16_t)m->energy_to_target >> 8);
    d[5] = (uint8_t)m->energy_to_target;
    d[6] = (uint8_t)m->r0_progress;
    d[7] = can_checksum(CAN_ID_STRATEGY, d);
}

static inline void can_strategy_unpack(const uint8_t d[8], can_strategy_t *m)
{
    m->version = (d[0] >> 4) & 0xFu;
    m->counter = (d[0]) & 0xFu;
    m->mission_profile = (d[1]) & 0x3u;
    m->mission_horizon = (d[1] >> 2) & 0x3u;
    m->thermal_ready = (d[1] & 0x10u) != 0u;
    m->fuse_authority_valid = (d[1] & 0x20u) != 0u;
    m->limp = (d[1] & 0x40u) != 0u;
    m->mission_fallback = (d[1] & 0x80u) != 0u;
    m->fuse_use = d[2];
    m->min_core_temp = d[3];
    m->energy_to_target = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->r0_progress = d[6];
}

/* 0x68A, from the AMS, every 100 ms: information only. What limits the current and in which segment, for 0.1, 10 and 30 s */
#define CAN_ID_BINDINGS 0x68Au
typedef struct
{
    uint8_t version;
    uint8_t counter;
    uint8_t discharge_100ms;
    uint8_t discharge_10s;
    uint8_t discharge_30s;
    uint8_t charge_100ms;
    uint8_t charge_10s;
    uint8_t charge_30s;
    uint8_t discharge_segment_100ms;
    uint8_t discharge_segment_10s;
    uint8_t discharge_segment_30s;
    uint8_t charge_segment_100ms;
    uint8_t charge_segment_10s;
    uint8_t charge_segment_30s;
} can_bindings_t;

static inline void can_bindings_pack(const can_bindings_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)(((m->version & 0xFu) << 4) |
                     ((m->counter & 0xFu)));
    d[1] = (uint8_t)(((m->discharge_100ms & 0xFu) << 4) |
                     ((m->discharge_10s & 0xFu)));
    d[2] = (uint8_t)(((m->discharge_30s & 0xFu) << 4) |
                     ((m->charge_100ms & 0xFu)));
    d[3] = (uint8_t)(((m->charge_10s & 0xFu) << 4) |
                     ((m->charge_30s & 0xFu)));
    d[4] = (uint8_t)(((m->discharge_segment_100ms & 0xFu) << 4) |
                     ((m->discharge_segment_10s & 0xFu)));
    d[5] = (uint8_t)(((m->discharge_segment_30s & 0xFu) << 4) |
                     ((m->charge_segment_100ms & 0xFu)));
    d[6] = (uint8_t)(((m->charge_segment_10s & 0xFu) << 4) |
                     ((m->charge_segment_30s & 0xFu)));
    d[7] = can_checksum(CAN_ID_BINDINGS, d);
}

static inline void can_bindings_unpack(const uint8_t d[8], can_bindings_t *m)
{
    m->version = (d[0] >> 4) & 0xFu;
    m->counter = (d[0]) & 0xFu;
    m->discharge_100ms = (d[1] >> 4) & 0xFu;
    m->discharge_10s = (d[1]) & 0xFu;
    m->discharge_30s = (d[2] >> 4) & 0xFu;
    m->charge_100ms = (d[2]) & 0xFu;
    m->charge_10s = (d[3] >> 4) & 0xFu;
    m->charge_30s = (d[3]) & 0xFu;
    m->discharge_segment_100ms = (d[4] >> 4) & 0xFu;
    m->discharge_segment_10s = (d[4]) & 0xFu;
    m->discharge_segment_30s = (d[5] >> 4) & 0xFu;
    m->charge_segment_100ms = (d[5]) & 0xFu;
    m->charge_segment_10s = (d[6] >> 4) & 0xFu;
    m->charge_segment_30s = (d[6]) & 0xFu;
}

/* 0x68B, from the AMS, every 100 ms: information only */
#define CAN_ID_CURRENT_SOURCE 0x68Bu
typedef struct
{
    uint8_t source;                   /* 0 none, 1 DHAB, 2 ADBMS2950 */
    uint8_t quality;                  /* 0 none, 1 not calibrated, 2 calibrated, 3 calibrated with a second sensor */
    uint8_t boundary;                 /* 1 = valid */
    uint8_t epoch;                    /* 1 */
    uint16_t sequence;                /* low half of the sample counter */
    uint16_t sample_age;              /* ms */
} can_current_source_t;

static inline void can_current_source_pack(const can_current_source_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)m->source;
    d[1] = (uint8_t)m->quality;
    d[2] = (uint8_t)m->boundary;
    d[3] = (uint8_t)m->epoch;
    d[4] = (uint8_t)((uint16_t)m->sequence >> 8);
    d[5] = (uint8_t)m->sequence;
    d[6] = (uint8_t)((uint16_t)m->sample_age >> 8);
    d[7] = (uint8_t)m->sample_age;
}

static inline void can_current_source_unpack(const uint8_t d[8], can_current_source_t *m)
{
    m->source = d[0];
    m->quality = d[1];
    m->boundary = d[2];
    m->epoch = d[3];
    m->sequence = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->sample_age = (uint16_t)(((uint16_t)d[6] << 8) | d[7]);
}

/* 0x68C, from the AMS, every 20 ms: after every sample of the current sensor. Average and RMS only in builds with the sample stream, else 0 */
#define CAN_ID_FAST_CURRENT 0x68Cu
typedef struct
{
    int16_t current;                  /* 0.1 A, discharge is positive */
    bool valid;
    bool average_valid;
    uint8_t sequence;
    int16_t average;                  /* 0.1 A, of the last 20 ms */
    uint16_t rms;                     /* 0.1 A, of the last 20 ms */
} can_fast_current_t;

static inline void can_fast_current_pack(const can_fast_current_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->current >> 8);
    d[1] = (uint8_t)m->current;
    d[2] = (uint8_t)((m->valid ? 0x01u : 0u) |
                     (m->average_valid ? 0x02u : 0u));
    d[3] = (uint8_t)m->sequence;
    d[4] = (uint8_t)((uint16_t)m->average >> 8);
    d[5] = (uint8_t)m->average;
    d[6] = (uint8_t)((uint16_t)m->rms >> 8);
    d[7] = (uint8_t)m->rms;
}

static inline void can_fast_current_unpack(const uint8_t d[8], can_fast_current_t *m)
{
    m->current = (int16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->valid = (d[2] & 0x01u) != 0u;
    m->average_valid = (d[2] & 0x02u) != 0u;
    m->sequence = d[3];
    m->average = (int16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->rms = (uint16_t)(((uint16_t)d[6] << 8) | d[7]);
}

#endif
