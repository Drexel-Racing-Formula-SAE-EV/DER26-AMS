/* Written by Tools/can_messages.py from can/messages.toml. Do not change it here.
 * Author: Mahad Faisal* (2026)
 *
 * One struct for each message, with the raw numbers of the message. _pack writes the
 * eight bytes, unused bits are 0. _unpack reads them and checks nothing.
 * A message with only its id is for a log: its fields are in can/MESSAGES.md. */
#ifndef AMS_ECU_MESSAGES_H
#define AMS_ECU_MESSAGES_H

#include <stdbool.h>
#include <stdint.h>

/* The same number: the other board knows the same messages */
#define CAN_MESSAGES_HASH 0x79455B1Bu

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
    uint8_t temp_reason;              /* temperature_fault_reason_t */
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

/* 0x690, from the AMS, every 500 ms */
#define CAN_ID_LOG_HEARTBEAT 0x690u

/* 0x691, from the AMS, every 500 ms */
#define CAN_ID_LOG_FAULT_REASONS 0x691u

/* 0x692, from the AMS, every 500 ms */
#define CAN_ID_LOG_PACK 0x692u

/* 0x693, from the AMS, every 500 ms */
#define CAN_ID_LOG_TEMP 0x693u

/* 0x694, from the AMS, every 500 ms */
#define CAN_ID_LOG_VOLTAGE_HEALTH 0x694u

/* 0x695, from the AMS, every 500 ms */
#define CAN_ID_LOG_TEMP_HEALTH 0x695u

/* 0x696, from the AMS, every 500 ms */
#define CAN_ID_LOG_CHARGER 0x696u

/* 0x697, from the AMS, every 500 ms */
#define CAN_ID_LOG_CURRENT 0x697u

/* 0x698, from the AMS, every 500 ms */
#define CAN_ID_LOG_CELL_CHIPS 0x698u

/* 0x699, from the AMS, every 500 ms */
#define CAN_ID_LOG_CELL_CHIP_COUNTS 0x699u

/* 0x69A, from the AMS, every 500 ms: ADBMS2950 */
#define CAN_ID_LOG_PACK_MONITOR 0x69Au

/* 0x69B, from the AMS, every 500 ms: one bit for each AMS_HEARTBEAT_* */
#define CAN_ID_LOG_TASKS 0x69Bu

/* 0x69C, from the AMS, every 500 ms */
#define CAN_ID_LOG_CAN 0x69Cu

/* 0x69D, from the AMS, every 500 ms */
#define CAN_ID_LOG_SAFETY 0x69Du

/* 0x69E, from the AMS, every 500 ms */
#define CAN_ID_LOG_WATCHDOG 0x69Eu

/* 0x69F, from the AMS, every 500 ms */
#define CAN_ID_LOG_CELL_CHIP_CHECKS 0x69Fu

/* 0x6A0, from the AMS, every 500 ms: three cells, each group once every 500 ms, 0xFFFF or 0 when not valid */
#define CAN_ID_LOG_CELLS 0x6A0u

/* 0x6A1, from the AMS, every 500 ms: three thermistors, each group once every 500 ms, -32768 when not valid */
#define CAN_ID_LOG_TEMPS 0x6A1u

/* 0x6A2, from the AMS, every 500 ms: one bit for each cell of a segment */
#define CAN_ID_LOG_CELL_MASKS 0x6A2u

/* 0x6A3, from the AMS, every 500 ms: one bit for each thermistor of a segment */
#define CAN_ID_LOG_TEMP_MASKS 0x6A3u

/* 0x6A4, from the AMS, every 500 ms: one bit for each thermistor of a segment */
#define CAN_ID_LOG_TEMP_BAD_MASKS 0x6A4u

/* 0x6A5, from the AMS, every 500 ms */
#define CAN_ID_LOG_CELL_CHECKSUMS 0x6A5u

/* 0x6A6, from the AMS, every 500 ms */
#define CAN_ID_LOG_CURRENT_ADC 0x6A6u

/* 0x6A7, from the AMS, every 500 ms */
#define CAN_ID_LOG_CHARGER_DETAIL 0x6A7u

/* 0x6A8, from the AMS, every 500 ms */
#define CAN_ID_LOG_TEMP_CHECKS 0x6A8u

/* 0x6A9, from the AMS, every 500 ms: one bit for each thermistor of a segment */
#define CAN_ID_LOG_TEMP_OPEN_SHORT 0x6A9u

/* 0x6AA, from the AMS, every 500 ms: one bit for each thermistor of a segment */
#define CAN_ID_LOG_TEMP_JUMP_RISE 0x6AAu

/* 0x6AB, from the AMS, every 500 ms: one bit for each cell of a segment */
#define CAN_ID_LOG_CELL_JUMP_STUCK 0x6ABu

/* 0x6AC, from the AMS, every 500 ms */
#define CAN_ID_LOG_RTOS_MEMORY 0x6ACu

/* 0x6AD, from the AMS, every 500 ms: comes before the frames of each segment */
#define CAN_ID_LOG_SNAPSHOT 0x6ADu

/* 0x6AE, from the AMS, every 500 ms: ADBMS2950, only a build with it. -32768 or 65535 when not valid */
#define CAN_ID_LOG_PACK_MONITOR_SAMPLE 0x6AEu

/* 0x6AF, from the AMS, every 500 ms: ADBMS2950, only a build with it */
#define CAN_ID_LOG_PACK_MONITOR_HEALTH 0x6AFu

/* 0x6B0, from the AMS, every 500 ms: ADBMS2950, only a build with it */
#define CAN_ID_LOG_PACK_MONITOR_RAW 0x6B0u

/* 0x6B1, from the AMS: the telemetry of 2025, only with AMS_ENABLE_LEGACY_CAN_TELEMETRY, never in the car */
#define CAN_ID_LOG_OLD_PAGES 0x6B1u

/* 0x6B2, from the AMS, every 500 ms: the segment that sets the limit */
#define CAN_ID_LOG_ESTIMATOR 0x6B2u

/* 0x6B3, from the AMS, every 500 ms */
#define CAN_ID_LOG_CAN_SEND 0x6B3u

/* 0x6B4, from the AMS, every 500 ms */
#define CAN_ID_LOG_ESTIMATOR_VOLTAGE 0x6B4u

/* 0x6B5, from the AMS, every 100 ms: 0x6B5 to 0x6C0 only with AMS_ENABLE_TUNING_CAN */
#define CAN_ID_LOG_EKF_STATE 0x6B5u

/* 0x6B6, from the AMS, every 100 ms */
#define CAN_ID_LOG_EKF_MODEL 0x6B6u

/* 0x6B7, from the AMS, every 500 ms */
#define CAN_ID_LOG_EKF_COVARIANCE 0x6B7u

/* 0x6B8, from the AMS, every 500 ms */
#define CAN_ID_LOG_EKF_SOH 0x6B8u

/* 0x6B9, from the AMS, every 500 ms */
#define CAN_ID_LOG_EKF_INPUTS 0x6B9u

/* 0x6BA, from the AMS, every 200 ms: 0x6BA to 0x6BC, 0x6BE and 0x6C0: horizon 0 to 3 is 0.1, 1, 10 and 30 s */
#define CAN_ID_LOG_LIMIT_DISCHARGE 0x6BAu

/* 0x6BB, from the AMS, every 200 ms */
#define CAN_ID_LOG_LIMIT_CHARGE 0x6BBu

/* 0x6BC, from the AMS, every 200 ms */
#define CAN_ID_LOG_LIMIT_BINDING 0x6BCu

/* 0x6BD, from the AMS, every 200 ms */
#define CAN_ID_LOG_FUSE 0x6BDu

/* 0x6BE, from the AMS, every 200 ms */
#define CAN_ID_LOG_FUSE_LIMIT 0x6BEu

/* 0x6BF, from the AMS, every 100 ms: pages 128 to 131: first charge estimate of segment 1 to 4, every 1000 ms */
#define CAN_ID_LOG_TUNING 0x6BFu

/* 0x6C0, from the AMS, every 200 ms */
#define CAN_ID_LOG_LIMIT_REASONS 0x6C0u

/* 0x6C1, from the AMS, every 1000 ms: 0xFF where a value is not valid */
#define CAN_ID_LOG_CELL_INFO 0x6C1u

/* 0x6C2, from the AMS, every 1000 ms: the last cell chip that reset by itself. Also at once after an event */
#define CAN_ID_LOG_CHIP_RESET 0x6C2u

/* 0x6C3, from the AMS, every 1000 ms: what blocks BMS_OK and lowers the limit. Also when it changes, at most every 100 ms */
#define CAN_ID_LOG_BLOCKERS 0x6C3u

/* 0x6C4, from the AMS, every 1000 ms: counts since the last frame */
#define CAN_ID_LOG_NOISE 0x6C4u

/* 0x6C5, from the AMS: the last crash, three times after each start */
#define CAN_ID_LOG_CRASH 0x6C5u

/* 0x6C6, from the AMS, every 200 ms: pages 0 to 3: cell chip of segment 1 to 4, page 4: processor */
#define CAN_ID_LOG_SUPPLY 0x6C6u

/* 0x6C7, from the AMS, every 250 ms: only with AMS_CURRENT_STREAM. Parts 0 to 2: the largest peaks from 100 Hz to 50 kHz, part 3: bands */
#define CAN_ID_LOG_NOISE_SPECTRUM 0x6C7u

/* 0x6C8, from the AMS, every 100 ms: one task each time */
#define CAN_ID_LOG_TASK 0x6C8u

/* 0x6C9, from the AMS, every 1000 ms: since the last frame */
#define CAN_ID_LOG_CAN_ERRORS 0x6C9u

/* 0x6CA, from the AMS, every 100 ms: a page each time. Counts from the start */
#define CAN_ID_LOG_WAITS 0x6CAu

/* 0x6CB, from the AMS, every 20 ms: only with AMS_CURRENT_STREAM, for 40 s after a fault: the pack current around it */
#define CAN_ID_LOG_FAULT_SNAPSHOT 0x6CBu

/* 0x6CC, from the AMS, every 500 ms: only with AMS_RACE_ENERGY, for Tools/race_budget. Energy since the start of the AMS, at the pack */
#define CAN_ID_LOG_RACE_ENERGY 0x6CCu

/* 0x6CD, from the AMS, every 500 ms: only with AMS_RACE_ENERGY, the charge to 0x6CC */
#define CAN_ID_LOG_RACE_CHARGE 0x6CDu

/* 0x6F0, from the ECU: what the ECU received from the AMS */
#define CAN_ID_ECU_FEEDBACK 0x6F0u

/* 0x700, from the ECU, every 10 ms: raw sensor counts */
#define CAN_ID_ECU_PEDALS 0x700u
typedef struct
{
    uint16_t apps1;
    uint16_t apps2;
    uint16_t brake1;
    uint16_t brake2;
} can_ecu_pedals_t;

static inline void can_ecu_pedals_pack(const can_ecu_pedals_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->apps1 >> 8);
    d[1] = (uint8_t)m->apps1;
    d[2] = (uint8_t)((uint16_t)m->apps2 >> 8);
    d[3] = (uint8_t)m->apps2;
    d[4] = (uint8_t)((uint16_t)m->brake1 >> 8);
    d[5] = (uint8_t)m->brake1;
    d[6] = (uint8_t)((uint16_t)m->brake2 >> 8);
    d[7] = (uint8_t)m->brake2;
}

static inline void can_ecu_pedals_unpack(const uint8_t d[8], can_ecu_pedals_t *m)
{
    m->apps1 = (uint16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->apps2 = (uint16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->brake1 = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->brake2 = (uint16_t)(((uint16_t)d[6] << 8) | d[7]);
}

/* 0x701, from the ECU, every 10 ms: torque of the last calculation after each step */
#define CAN_ID_ECU_TORQUE_STEPS 0x701u
typedef struct
{
    int16_t after_pedal;              /* 0.1 Nm */
    int16_t after_inverter;           /* 0.1 Nm */
    int16_t after_ceiling;            /* 0.1 Nm */
    int16_t after_ramp;               /* 0.1 Nm */
} can_ecu_torque_steps_t;

static inline void can_ecu_torque_steps_pack(const can_ecu_torque_steps_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->after_pedal >> 8);
    d[1] = (uint8_t)m->after_pedal;
    d[2] = (uint8_t)((uint16_t)m->after_inverter >> 8);
    d[3] = (uint8_t)m->after_inverter;
    d[4] = (uint8_t)((uint16_t)m->after_ceiling >> 8);
    d[5] = (uint8_t)m->after_ceiling;
    d[6] = (uint8_t)((uint16_t)m->after_ramp >> 8);
    d[7] = (uint8_t)m->after_ramp;
}

static inline void can_ecu_torque_steps_unpack(const uint8_t d[8], can_ecu_torque_steps_t *m)
{
    m->after_pedal = (int16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->after_inverter = (int16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->after_ceiling = (int16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->after_ramp = (int16_t)(((uint16_t)d[6] << 8) | d[7]);
}

/* 0x702, from the ECU, every 10 ms: set_by and the lowered bits have the numbers of torque_by_t */
#define CAN_ID_ECU_TORQUE_SENT 0x702u
typedef struct
{
    int16_t after_battery;            /* 0.1 Nm */
    int16_t sent;                     /* 0.1 Nm */
    uint8_t set_by;
    uint8_t clamp_reason;
    uint16_t lowered_by;              /* one bit for each step that lowered it since the last message */
} can_ecu_torque_sent_t;

static inline void can_ecu_torque_sent_pack(const can_ecu_torque_sent_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->after_battery >> 8);
    d[1] = (uint8_t)m->after_battery;
    d[2] = (uint8_t)((uint16_t)m->sent >> 8);
    d[3] = (uint8_t)m->sent;
    d[4] = (uint8_t)m->set_by;
    d[5] = (uint8_t)m->clamp_reason;
    d[6] = (uint8_t)((uint16_t)m->lowered_by >> 8);
    d[7] = (uint8_t)m->lowered_by;
}

static inline void can_ecu_torque_sent_unpack(const uint8_t d[8], can_ecu_torque_sent_t *m)
{
    m->after_battery = (int16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->sent = (int16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->set_by = d[4];
    m->clamp_reason = d[5];
    m->lowered_by = (uint16_t)(((uint16_t)d[6] << 8) | d[7]);
}

/* 0x703, from the ECU, every 20 ms */
#define CAN_ID_ECU_STATE 0x703u
typedef struct
{
    uint8_t throttle;                 /* % */
    uint8_t brake;                    /* % */
    uint8_t ready_state;              /* 0 waits for high voltage, 1 for the button to be released, 2 for the start conditions, 3 buzzer, 4 ready to drive */
    uint8_t battery_state;            /* ecu_battery_authority_state_t */
    bool firmware_ok;
    bool inverter_enable;
    bool inverter_power;
    bool brake_light;
    bool ready_brake_applied;
    bool lift_pedal;
    bool pedal_unproven;
    bool pedal_warning;
    bool brake_warning;
    bool hv_bms_warning;
    bool ready_button;
    bool tsal;
    bool inverter_ok_pin;
    bool imd_pin_bad;
    bool bms_pin_bad;
    bool bspd_pin_ok;
    bool rearm_required;
    bool torque_valid;
    bool residual_fault;
    bool discharge_limit_valid;
    bool discharge_limit_old;
    bool inverter_latched;
    bool inverter_start_late;
    bool torque_overrun;
    int8_t apps1_percent;             /* % */
    int8_t apps2_percent;             /* % */
} can_ecu_state_t;

static inline void can_ecu_state_pack(const can_ecu_state_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)m->throttle;
    d[1] = (uint8_t)m->brake;
    d[2] = (uint8_t)(((m->ready_state & 0xFu)) |
                     ((m->battery_state & 0xFu) << 4));
    d[3] = (uint8_t)((m->firmware_ok ? 0x01u : 0u) |
                     (m->inverter_enable ? 0x02u : 0u) |
                     (m->inverter_power ? 0x04u : 0u) |
                     (m->brake_light ? 0x08u : 0u) |
                     (m->ready_brake_applied ? 0x10u : 0u) |
                     (m->lift_pedal ? 0x20u : 0u) |
                     (m->pedal_unproven ? 0x40u : 0u) |
                     (m->pedal_warning ? 0x80u : 0u));
    d[4] = (uint8_t)((m->brake_warning ? 0x01u : 0u) |
                     (m->hv_bms_warning ? 0x02u : 0u) |
                     (m->ready_button ? 0x04u : 0u) |
                     (m->tsal ? 0x08u : 0u) |
                     (m->inverter_ok_pin ? 0x10u : 0u) |
                     (m->imd_pin_bad ? 0x20u : 0u) |
                     (m->bms_pin_bad ? 0x40u : 0u) |
                     (m->bspd_pin_ok ? 0x80u : 0u));
    d[5] = (uint8_t)((m->rearm_required ? 0x01u : 0u) |
                     (m->torque_valid ? 0x02u : 0u) |
                     (m->residual_fault ? 0x04u : 0u) |
                     (m->discharge_limit_valid ? 0x08u : 0u) |
                     (m->discharge_limit_old ? 0x10u : 0u) |
                     (m->inverter_latched ? 0x20u : 0u) |
                     (m->inverter_start_late ? 0x40u : 0u) |
                     (m->torque_overrun ? 0x80u : 0u));
    d[6] = (uint8_t)m->apps1_percent;
    d[7] = (uint8_t)m->apps2_percent;
}

static inline void can_ecu_state_unpack(const uint8_t d[8], can_ecu_state_t *m)
{
    m->throttle = d[0];
    m->brake = d[1];
    m->ready_state = (d[2]) & 0xFu;
    m->battery_state = (d[2] >> 4) & 0xFu;
    m->firmware_ok = (d[3] & 0x01u) != 0u;
    m->inverter_enable = (d[3] & 0x02u) != 0u;
    m->inverter_power = (d[3] & 0x04u) != 0u;
    m->brake_light = (d[3] & 0x08u) != 0u;
    m->ready_brake_applied = (d[3] & 0x10u) != 0u;
    m->lift_pedal = (d[3] & 0x20u) != 0u;
    m->pedal_unproven = (d[3] & 0x40u) != 0u;
    m->pedal_warning = (d[3] & 0x80u) != 0u;
    m->brake_warning = (d[4] & 0x01u) != 0u;
    m->hv_bms_warning = (d[4] & 0x02u) != 0u;
    m->ready_button = (d[4] & 0x04u) != 0u;
    m->tsal = (d[4] & 0x08u) != 0u;
    m->inverter_ok_pin = (d[4] & 0x10u) != 0u;
    m->imd_pin_bad = (d[4] & 0x20u) != 0u;
    m->bms_pin_bad = (d[4] & 0x40u) != 0u;
    m->bspd_pin_ok = (d[4] & 0x80u) != 0u;
    m->rearm_required = (d[5] & 0x01u) != 0u;
    m->torque_valid = (d[5] & 0x02u) != 0u;
    m->residual_fault = (d[5] & 0x04u) != 0u;
    m->discharge_limit_valid = (d[5] & 0x08u) != 0u;
    m->discharge_limit_old = (d[5] & 0x10u) != 0u;
    m->inverter_latched = (d[5] & 0x20u) != 0u;
    m->inverter_start_late = (d[5] & 0x40u) != 0u;
    m->torque_overrun = (d[5] & 0x80u) != 0u;
    m->apps1_percent = (int8_t)d[6];
    m->apps2_percent = (int8_t)d[7];
}

/* 0x704, from the ECU, every 20 ms: each bit: the fault was there since the last message. What each does is in ecu_fault_table.h */
#define CAN_ID_ECU_FAULTS 0x704u
typedef struct
{
    bool hard_fault;
    bool imd;
    bool bms;
    bool bspd;
    bool cm200_fault;
    bool cm200_not_ready;
    bool ams_health;
    bool ams_no_torque;
    bool can;
    bool can_rx;
    bool can_tx;
    bool can_hardware;
    bool pedal;
    bool brake;
    bool brake_and_pedal;
    bool pack_current;
    bool coolant;
    bool torque_late;
    bool task_stuck;
    bool startup;
    bool can_not_started;
    bool cm200_fault_pin;
    bool cli;
    bool accelerometer;
    bool dashboard;
    uint8_t side_tasks_stopped;       /* one bit each: CLI, accelerometer, dashboard, logger */
    int8_t brake1_percent;            /* % */
    int8_t brake2_percent;            /* % */
    uint8_t rolling_counter;
} can_ecu_faults_t;

static inline void can_ecu_faults_pack(const can_ecu_faults_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((m->hard_fault ? 0x01u : 0u) |
                     (m->imd ? 0x02u : 0u) |
                     (m->bms ? 0x04u : 0u) |
                     (m->bspd ? 0x08u : 0u) |
                     (m->cm200_fault ? 0x10u : 0u) |
                     (m->cm200_not_ready ? 0x20u : 0u) |
                     (m->ams_health ? 0x40u : 0u) |
                     (m->ams_no_torque ? 0x80u : 0u));
    d[1] = (uint8_t)((m->can ? 0x01u : 0u) |
                     (m->can_rx ? 0x02u : 0u) |
                     (m->can_tx ? 0x04u : 0u) |
                     (m->can_hardware ? 0x08u : 0u) |
                     (m->pedal ? 0x10u : 0u) |
                     (m->brake ? 0x20u : 0u) |
                     (m->brake_and_pedal ? 0x40u : 0u) |
                     (m->pack_current ? 0x80u : 0u));
    d[2] = (uint8_t)((m->coolant ? 0x01u : 0u) |
                     (m->torque_late ? 0x02u : 0u) |
                     (m->task_stuck ? 0x04u : 0u) |
                     (m->startup ? 0x08u : 0u) |
                     (m->can_not_started ? 0x10u : 0u) |
                     (m->cm200_fault_pin ? 0x20u : 0u) |
                     (m->cli ? 0x40u : 0u) |
                     (m->accelerometer ? 0x80u : 0u));
    d[3] = (uint8_t)((m->dashboard ? 0x01u : 0u));
    d[4] = (uint8_t)m->side_tasks_stopped;
    d[5] = (uint8_t)m->brake1_percent;
    d[6] = (uint8_t)m->brake2_percent;
    d[7] = (uint8_t)m->rolling_counter;
}

static inline void can_ecu_faults_unpack(const uint8_t d[8], can_ecu_faults_t *m)
{
    m->hard_fault = (d[0] & 0x01u) != 0u;
    m->imd = (d[0] & 0x02u) != 0u;
    m->bms = (d[0] & 0x04u) != 0u;
    m->bspd = (d[0] & 0x08u) != 0u;
    m->cm200_fault = (d[0] & 0x10u) != 0u;
    m->cm200_not_ready = (d[0] & 0x20u) != 0u;
    m->ams_health = (d[0] & 0x40u) != 0u;
    m->ams_no_torque = (d[0] & 0x80u) != 0u;
    m->can = (d[1] & 0x01u) != 0u;
    m->can_rx = (d[1] & 0x02u) != 0u;
    m->can_tx = (d[1] & 0x04u) != 0u;
    m->can_hardware = (d[1] & 0x08u) != 0u;
    m->pedal = (d[1] & 0x10u) != 0u;
    m->brake = (d[1] & 0x20u) != 0u;
    m->brake_and_pedal = (d[1] & 0x40u) != 0u;
    m->pack_current = (d[1] & 0x80u) != 0u;
    m->coolant = (d[2] & 0x01u) != 0u;
    m->torque_late = (d[2] & 0x02u) != 0u;
    m->task_stuck = (d[2] & 0x04u) != 0u;
    m->startup = (d[2] & 0x08u) != 0u;
    m->can_not_started = (d[2] & 0x10u) != 0u;
    m->cm200_fault_pin = (d[2] & 0x20u) != 0u;
    m->cli = (d[2] & 0x40u) != 0u;
    m->accelerometer = (d[2] & 0x80u) != 0u;
    m->dashboard = (d[3] & 0x01u) != 0u;
    m->side_tasks_stopped = d[4];
    m->brake1_percent = (int8_t)d[5];
    m->brake2_percent = (int8_t)d[6];
    m->rolling_counter = d[7];
}

/* 0x705, from the ECU, every 20 ms: the measured-current limiter */
#define CAN_ID_ECU_LIMITER 0x705u
typedef struct
{
    int16_t torque_limit;             /* 0.1 Nm */
    uint16_t current_target;          /* 0.1 A */
    uint16_t gain;                    /* 0.001 */
    uint8_t over_limit;               /* 2 ms */
    uint8_t fault_reason;
    bool fault;
    bool data_lost;
    bool fast_current;
} can_ecu_limiter_t;

static inline void can_ecu_limiter_pack(const can_ecu_limiter_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->torque_limit >> 8);
    d[1] = (uint8_t)m->torque_limit;
    d[2] = (uint8_t)((uint16_t)m->current_target >> 8);
    d[3] = (uint8_t)m->current_target;
    d[4] = (uint8_t)((uint16_t)m->gain >> 8);
    d[5] = (uint8_t)m->gain;
    d[6] = (uint8_t)m->over_limit;
    d[7] = (uint8_t)(((m->fault_reason & 0xFu)) |
                     (m->fault ? 0x10u : 0u) |
                     (m->data_lost ? 0x20u : 0u) |
                     (m->fast_current ? 0x40u : 0u));
}

static inline void can_ecu_limiter_unpack(const uint8_t d[8], can_ecu_limiter_t *m)
{
    m->torque_limit = (int16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->current_target = (uint16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->gain = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->over_limit = d[6];
    m->fault_reason = (d[7]) & 0xFu;
    m->fault = (d[7] & 0x10u) != 0u;
    m->data_lost = (d[7] & 0x20u) != 0u;
    m->fast_current = (d[7] & 0x40u) != 0u;
}

/* 0x706, from the ECU, every 200 ms */
#define CAN_ID_ECU_ACCELERATION 0x706u
typedef struct
{
    int16_t x;                        /* 0.001 g */
    int16_t y;                        /* 0.001 g */
    int16_t z;                        /* 0.001 g */
    int16_t temperature;              /* 0.1 C */
} can_ecu_acceleration_t;

static inline void can_ecu_acceleration_pack(const can_ecu_acceleration_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->x >> 8);
    d[1] = (uint8_t)m->x;
    d[2] = (uint8_t)((uint16_t)m->y >> 8);
    d[3] = (uint8_t)m->y;
    d[4] = (uint8_t)((uint16_t)m->z >> 8);
    d[5] = (uint8_t)m->z;
    d[6] = (uint8_t)((uint16_t)m->temperature >> 8);
    d[7] = (uint8_t)m->temperature;
}

static inline void can_ecu_acceleration_unpack(const uint8_t d[8], can_ecu_acceleration_t *m)
{
    m->x = (int16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->y = (int16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->z = (int16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->temperature = (int16_t)(((uint16_t)d[6] << 8) | d[7]);
}

/* 0x707, from the ECU, every 200 ms */
#define CAN_ID_ECU_ROTATION 0x707u
typedef struct
{
    int16_t x;                        /* 0.1 deg/s */
    int16_t y;                        /* 0.1 deg/s */
    int16_t z;                        /* 0.1 deg/s */
    uint16_t bus_freed;               /* times the sensor bus had to be freed */
} can_ecu_rotation_t;

static inline void can_ecu_rotation_pack(const can_ecu_rotation_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->x >> 8);
    d[1] = (uint8_t)m->x;
    d[2] = (uint8_t)((uint16_t)m->y >> 8);
    d[3] = (uint8_t)m->y;
    d[4] = (uint8_t)((uint16_t)m->z >> 8);
    d[5] = (uint8_t)m->z;
    d[6] = (uint8_t)((uint16_t)m->bus_freed >> 8);
    d[7] = (uint8_t)m->bus_freed;
}

static inline void can_ecu_rotation_unpack(const uint8_t d[8], can_ecu_rotation_t *m)
{
    m->x = (int16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->y = (int16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->z = (int16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->bus_freed = (uint16_t)(((uint16_t)d[6] << 8) | d[7]);
}

/* 0x708, from the ECU, every 200 ms: -32768: not known */
#define CAN_ID_ECU_COOLANT 0x708u
typedef struct
{
    int16_t pressure;                 /* 0.01 psi */
    int16_t flow;                     /* 0.01 l/min */
    int16_t temp_in;                  /* 0.1 C */
    int16_t temp_out;                 /* 0.1 C */
} can_ecu_coolant_t;

static inline void can_ecu_coolant_pack(const can_ecu_coolant_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->pressure >> 8);
    d[1] = (uint8_t)m->pressure;
    d[2] = (uint8_t)((uint16_t)m->flow >> 8);
    d[3] = (uint8_t)m->flow;
    d[4] = (uint8_t)((uint16_t)m->temp_in >> 8);
    d[5] = (uint8_t)m->temp_in;
    d[6] = (uint8_t)((uint16_t)m->temp_out >> 8);
    d[7] = (uint8_t)m->temp_out;
}

static inline void can_ecu_coolant_unpack(const uint8_t d[8], can_ecu_coolant_t *m)
{
    m->pressure = (int16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->flow = (int16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->temp_in = (int16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->temp_out = (int16_t)(((uint16_t)d[6] << 8) | d[7]);
}

/* 0x709, from the ECU, every 200 ms */
#define CAN_ID_ECU_PUMP 0x709u
typedef struct
{
    uint16_t command;                 /* 0.1 % */
    uint8_t s_duty;                   /* % */
    uint8_t gate_duty;                /* % */
    uint16_t fault_flags;
    uint8_t pump_flags;
    uint8_t mode;                     /* 0 automatic, 1 full speed after a fault, 2 by hand */
    bool sensors_valid;
} can_ecu_pump_t;

static inline void can_ecu_pump_pack(const can_ecu_pump_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->command >> 8);
    d[1] = (uint8_t)m->command;
    d[2] = (uint8_t)m->s_duty;
    d[3] = (uint8_t)m->gate_duty;
    d[4] = (uint8_t)((uint16_t)m->fault_flags >> 8);
    d[5] = (uint8_t)m->fault_flags;
    d[6] = (uint8_t)m->pump_flags;
    d[7] = (uint8_t)(((m->mode & 0xFu)) |
                     (m->sensors_valid ? 0x10u : 0u));
}

static inline void can_ecu_pump_unpack(const uint8_t d[8], can_ecu_pump_t *m)
{
    m->command = (uint16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->s_duty = d[2];
    m->gate_duty = d[3];
    m->fault_flags = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->pump_flags = d[6];
    m->mode = (d[7]) & 0xFu;
    m->sensors_valid = (d[7] & 0x10u) != 0u;
}

/* 0x70A, from the ECU, every 100 ms: 65535: that or longer */
#define CAN_ID_ECU_TIMING 0x70Au
typedef struct
{
    uint16_t torque_last;             /* us */
    uint16_t torque_longest;          /* us */
    uint16_t last_check_last;         /* us */
    uint16_t last_check_longest;      /* us */
} can_ecu_timing_t;

static inline void can_ecu_timing_pack(const can_ecu_timing_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->torque_last >> 8);
    d[1] = (uint8_t)m->torque_last;
    d[2] = (uint8_t)((uint16_t)m->torque_longest >> 8);
    d[3] = (uint8_t)m->torque_longest;
    d[4] = (uint8_t)((uint16_t)m->last_check_last >> 8);
    d[5] = (uint8_t)m->last_check_last;
    d[6] = (uint8_t)((uint16_t)m->last_check_longest >> 8);
    d[7] = (uint8_t)m->last_check_longest;
}

static inline void can_ecu_timing_unpack(const uint8_t d[8], can_ecu_timing_t *m)
{
    m->torque_last = (uint16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->torque_longest = (uint16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->last_check_last = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->last_check_longest = (uint16_t)(((uint16_t)d[6] << 8) | d[7]);
}

/* 0x70B, from the ECU, every 100 ms: 65535: that or longer, or never */
#define CAN_ID_ECU_AGES 0x70Bu
typedef struct
{
    uint16_t ams_limit;               /* ms */
    uint16_t ams_status;              /* ms */
    uint16_t inverter_state;          /* ms */
    uint16_t inverter_torque;         /* ms */
} can_ecu_ages_t;

static inline void can_ecu_ages_pack(const can_ecu_ages_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->ams_limit >> 8);
    d[1] = (uint8_t)m->ams_limit;
    d[2] = (uint8_t)((uint16_t)m->ams_status >> 8);
    d[3] = (uint8_t)m->ams_status;
    d[4] = (uint8_t)((uint16_t)m->inverter_state >> 8);
    d[5] = (uint8_t)m->inverter_state;
    d[6] = (uint8_t)((uint16_t)m->inverter_torque >> 8);
    d[7] = (uint8_t)m->inverter_torque;
}

static inline void can_ecu_ages_unpack(const uint8_t d[8], can_ecu_ages_t *m)
{
    m->ams_limit = (uint16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->ams_status = (uint16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->inverter_state = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->inverter_torque = (uint16_t)(((uint16_t)d[6] << 8) | d[7]);
}

/* 0x70C, from the ECU, every 100 ms */
#define CAN_ID_ECU_INVERTER_CHECK 0x70Cu
typedef struct
{
    uint16_t echo_mismatches;
    uint16_t restarts;
    int16_t voltage_difference;       /* 0.1 V, inverter minus AMS */
    bool voltage_compared;
    bool voltage_mismatch;
    bool echo_warning;
    bool counter_warning;
    bool timer_warning;
    bool echo_fault;
    bool counter_fault;
    bool timer_reset_fault;
    uint8_t frames_bad;               /* wraps */
} can_ecu_inverter_check_t;

static inline void can_ecu_inverter_check_pack(const can_ecu_inverter_check_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->echo_mismatches >> 8);
    d[1] = (uint8_t)m->echo_mismatches;
    d[2] = (uint8_t)((uint16_t)m->restarts >> 8);
    d[3] = (uint8_t)m->restarts;
    d[4] = (uint8_t)((uint16_t)m->voltage_difference >> 8);
    d[5] = (uint8_t)m->voltage_difference;
    d[6] = (uint8_t)((m->voltage_compared ? 0x01u : 0u) |
                     (m->voltage_mismatch ? 0x02u : 0u) |
                     (m->echo_warning ? 0x04u : 0u) |
                     (m->counter_warning ? 0x08u : 0u) |
                     (m->timer_warning ? 0x10u : 0u) |
                     (m->echo_fault ? 0x20u : 0u) |
                     (m->counter_fault ? 0x40u : 0u) |
                     (m->timer_reset_fault ? 0x80u : 0u));
    d[7] = (uint8_t)m->frames_bad;
}

static inline void can_ecu_inverter_check_unpack(const uint8_t d[8], can_ecu_inverter_check_t *m)
{
    m->echo_mismatches = (uint16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->restarts = (uint16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->voltage_difference = (int16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->voltage_compared = (d[6] & 0x01u) != 0u;
    m->voltage_mismatch = (d[6] & 0x02u) != 0u;
    m->echo_warning = (d[6] & 0x04u) != 0u;
    m->counter_warning = (d[6] & 0x08u) != 0u;
    m->timer_warning = (d[6] & 0x10u) != 0u;
    m->echo_fault = (d[6] & 0x20u) != 0u;
    m->counter_fault = (d[6] & 0x40u) != 0u;
    m->timer_reset_fault = (d[6] & 0x80u) != 0u;
    m->frames_bad = d[7];
}

/* 0x70D, from the ECU, every 100 ms: 0 in builds that measure the current instead */
#define CAN_ID_ECU_CURRENT_MODEL 0x70Du
typedef struct
{
    int16_t lowest;                   /* 0.1 A */
    int16_t highest;                  /* 0.1 A */
    uint16_t violations;
    uint8_t steady_steps;
    uint8_t change_steps;
} can_ecu_current_model_t;

static inline void can_ecu_current_model_pack(const can_ecu_current_model_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->lowest >> 8);
    d[1] = (uint8_t)m->lowest;
    d[2] = (uint8_t)((uint16_t)m->highest >> 8);
    d[3] = (uint8_t)m->highest;
    d[4] = (uint8_t)((uint16_t)m->violations >> 8);
    d[5] = (uint8_t)m->violations;
    d[6] = (uint8_t)m->steady_steps;
    d[7] = (uint8_t)m->change_steps;
}

static inline void can_ecu_current_model_unpack(const uint8_t d[8], can_ecu_current_model_t *m)
{
    m->lowest = (int16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->highest = (int16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->violations = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->steady_steps = d[6];
    m->change_steps = d[7];
}

/* 0x70E, from the ECU: when it happens. A row of the ECU's event file */
#define CAN_ID_ECU_EVENT 0x70Eu
typedef struct
{
    uint8_t number;                   /* ecu_event_id_t */
    uint8_t edge;                     /* ecu_event_edge_t */
    uint16_t duration;                /* ms, 65535: that or longer */
    int32_t value;
} can_ecu_event_t;

static inline void can_ecu_event_pack(const can_ecu_event_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)m->number;
    d[1] = (uint8_t)m->edge;
    d[2] = (uint8_t)((uint16_t)m->duration >> 8);
    d[3] = (uint8_t)m->duration;
    d[4] = (uint8_t)((uint32_t)m->value >> 24);
    d[5] = (uint8_t)((uint32_t)m->value >> 16);
    d[6] = (uint8_t)((uint32_t)m->value >> 8);
    d[7] = (uint8_t)m->value;
}

static inline void can_ecu_event_unpack(const uint8_t d[8], can_ecu_event_t *m)
{
    m->number = d[0];
    m->edge = d[1];
    m->duration = (uint16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->value = (int32_t)(((uint32_t)d[4] << 24) | ((uint32_t)d[5] << 16) | ((uint32_t)d[6] << 8) | d[7]);
}

/* 0x70F, from the ECU: when a setup register of the chip changed */
#define CAN_ID_ECU_REGISTER 0x70Fu
typedef struct
{
    uint8_t number;
    uint32_t value;
} can_ecu_register_t;

static inline void can_ecu_register_pack(const can_ecu_register_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)m->number;
    d[1] = 0u;
    d[2] = 0u;
    d[3] = 0u;
    d[4] = (uint8_t)((uint32_t)m->value >> 24);
    d[5] = (uint8_t)((uint32_t)m->value >> 16);
    d[6] = (uint8_t)((uint32_t)m->value >> 8);
    d[7] = (uint8_t)m->value;
}

static inline void can_ecu_register_unpack(const uint8_t d[8], can_ecu_register_t *m)
{
    m->number = d[0];
    m->value = ((uint32_t)d[4] << 24) | ((uint32_t)d[5] << 16) | ((uint32_t)d[6] << 8) | d[7];
}

/* 0x710, from the ECU, every 1000 ms: wrap */
#define CAN_ID_ECU_CAN_RECEIVED 0x710u
typedef struct
{
    uint32_t used;
    uint32_t ignored;
} can_ecu_can_received_t;

static inline void can_ecu_can_received_pack(const can_ecu_can_received_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint32_t)m->used >> 24);
    d[1] = (uint8_t)((uint32_t)m->used >> 16);
    d[2] = (uint8_t)((uint32_t)m->used >> 8);
    d[3] = (uint8_t)m->used;
    d[4] = (uint8_t)((uint32_t)m->ignored >> 24);
    d[5] = (uint8_t)((uint32_t)m->ignored >> 16);
    d[6] = (uint8_t)((uint32_t)m->ignored >> 8);
    d[7] = (uint8_t)m->ignored;
}

static inline void can_ecu_can_received_unpack(const uint8_t d[8], can_ecu_can_received_t *m)
{
    m->used = ((uint32_t)d[0] << 24) | ((uint32_t)d[1] << 16) | ((uint32_t)d[2] << 8) | d[3];
    m->ignored = ((uint32_t)d[4] << 24) | ((uint32_t)d[5] << 16) | ((uint32_t)d[6] << 8) | d[7];
}

/* 0x711, from the ECU, every 1000 ms: wrap */
#define CAN_ID_ECU_CAN_RECEIVE_ERRORS 0x711u
typedef struct
{
    uint16_t malformed;
    uint16_t remote;
    uint16_t overruns;
    uint16_t overruns_detail;
} can_ecu_can_receive_errors_t;

static inline void can_ecu_can_receive_errors_pack(const can_ecu_can_receive_errors_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->malformed >> 8);
    d[1] = (uint8_t)m->malformed;
    d[2] = (uint8_t)((uint16_t)m->remote >> 8);
    d[3] = (uint8_t)m->remote;
    d[4] = (uint8_t)((uint16_t)m->overruns >> 8);
    d[5] = (uint8_t)m->overruns;
    d[6] = (uint8_t)((uint16_t)m->overruns_detail >> 8);
    d[7] = (uint8_t)m->overruns_detail;
}

static inline void can_ecu_can_receive_errors_unpack(const uint8_t d[8], can_ecu_can_receive_errors_t *m)
{
    m->malformed = (uint16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->remote = (uint16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->overruns = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->overruns_detail = (uint16_t)(((uint16_t)d[6] << 8) | d[7]);
}

/* 0x712, from the ECU, every 1000 ms: torque messages. Wrap */
#define CAN_ID_ECU_CAN_TORQUE 0x712u
typedef struct
{
    uint16_t sent;
    uint16_t lost;
    uint16_t resent;
    uint16_t rejected;
} can_ecu_can_torque_t;

static inline void can_ecu_can_torque_pack(const can_ecu_can_torque_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->sent >> 8);
    d[1] = (uint8_t)m->sent;
    d[2] = (uint8_t)((uint16_t)m->lost >> 8);
    d[3] = (uint8_t)m->lost;
    d[4] = (uint8_t)((uint16_t)m->resent >> 8);
    d[5] = (uint8_t)m->resent;
    d[6] = (uint8_t)((uint16_t)m->rejected >> 8);
    d[7] = (uint8_t)m->rejected;
}

static inline void can_ecu_can_torque_unpack(const uint8_t d[8], can_ecu_can_torque_t *m)
{
    m->sent = (uint16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->lost = (uint16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->resent = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->rejected = (uint16_t)(((uint16_t)d[6] << 8) | d[7]);
}

/* 0x713, from the ECU, every 1000 ms */
#define CAN_ID_ECU_CAN_WAIT 0x713u
typedef struct
{
    uint16_t wait_longest;            /* us */
    uint16_t wait_timeouts;
    uint16_t complete_timeouts;
    uint8_t last_rejection_reason;
    uint8_t late_calculations;        /* wraps */
} can_ecu_can_wait_t;

static inline void can_ecu_can_wait_pack(const can_ecu_can_wait_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->wait_longest >> 8);
    d[1] = (uint8_t)m->wait_longest;
    d[2] = (uint8_t)((uint16_t)m->wait_timeouts >> 8);
    d[3] = (uint8_t)m->wait_timeouts;
    d[4] = (uint8_t)((uint16_t)m->complete_timeouts >> 8);
    d[5] = (uint8_t)m->complete_timeouts;
    d[6] = (uint8_t)m->last_rejection_reason;
    d[7] = (uint8_t)m->late_calculations;
}

static inline void can_ecu_can_wait_unpack(const uint8_t d[8], can_ecu_can_wait_t *m)
{
    m->wait_longest = (uint16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->wait_timeouts = (uint16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->complete_timeouts = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->last_rejection_reason = d[6];
    m->late_calculations = d[7];
}

/* 0x714, from the ECU, every 1000 ms: messages after the torque message. Wrap */
#define CAN_ID_ECU_CAN_OTHER 0x714u
typedef struct
{
    uint32_t sent;                    /* this logger data */
    uint16_t lost;
    uint16_t dropped;
} can_ecu_can_other_t;

static inline void can_ecu_can_other_pack(const can_ecu_can_other_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint32_t)m->sent >> 24);
    d[1] = (uint8_t)((uint32_t)m->sent >> 16);
    d[2] = (uint8_t)((uint32_t)m->sent >> 8);
    d[3] = (uint8_t)m->sent;
    d[4] = (uint8_t)((uint16_t)m->lost >> 8);
    d[5] = (uint8_t)m->lost;
    d[6] = (uint8_t)((uint16_t)m->dropped >> 8);
    d[7] = (uint8_t)m->dropped;
}

static inline void can_ecu_can_other_unpack(const uint8_t d[8], can_ecu_can_other_t *m)
{
    m->sent = ((uint32_t)d[0] << 24) | ((uint32_t)d[1] << 16) | ((uint32_t)d[2] << 8) | d[3];
    m->lost = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->dropped = (uint16_t)(((uint16_t)d[6] << 8) | d[7]);
}

/* 0x715, from the ECU, every 1000 ms: wrap */
#define CAN_ID_ECU_CAN_HEALTH 0x715u
typedef struct
{
    uint16_t soft_errors;
    uint16_t recoveries;
    uint16_t restarts;
    uint16_t receive_recoveries;
} can_ecu_can_health_t;

static inline void can_ecu_can_health_pack(const can_ecu_can_health_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->soft_errors >> 8);
    d[1] = (uint8_t)m->soft_errors;
    d[2] = (uint8_t)((uint16_t)m->recoveries >> 8);
    d[3] = (uint8_t)m->recoveries;
    d[4] = (uint8_t)((uint16_t)m->restarts >> 8);
    d[5] = (uint8_t)m->restarts;
    d[6] = (uint8_t)((uint16_t)m->receive_recoveries >> 8);
    d[7] = (uint8_t)m->receive_recoveries;
}

static inline void can_ecu_can_health_unpack(const uint8_t d[8], can_ecu_can_health_t *m)
{
    m->soft_errors = (uint16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->recoveries = (uint16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->restarts = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->receive_recoveries = (uint16_t)(((uint16_t)d[6] << 8) | d[7]);
}

/* 0x716, from the ECU, every 1000 ms: 0x6F0. Wrap */
#define CAN_ID_ECU_CAN_FEEDBACK 0x716u
typedef struct
{
    uint16_t sent;
    uint16_t lost;
    uint16_t deferred;
    uint16_t failed;
} can_ecu_can_feedback_t;

static inline void can_ecu_can_feedback_pack(const can_ecu_can_feedback_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->sent >> 8);
    d[1] = (uint8_t)m->sent;
    d[2] = (uint8_t)((uint16_t)m->lost >> 8);
    d[3] = (uint8_t)m->lost;
    d[4] = (uint8_t)((uint16_t)m->deferred >> 8);
    d[5] = (uint8_t)m->deferred;
    d[6] = (uint8_t)((uint16_t)m->failed >> 8);
    d[7] = (uint8_t)m->failed;
}

static inline void can_ecu_can_feedback_unpack(const uint8_t d[8], can_ecu_can_feedback_t *m)
{
    m->sent = (uint16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->lost = (uint16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->deferred = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->failed = (uint16_t)(((uint16_t)d[6] << 8) | d[7]);
}

/* 0x717, from the ECU, every 1000 ms */
#define CAN_ID_ECU_CAN_ERROR 0x717u
typedef struct
{
    uint32_t last_error;              /* HAL_CAN_ERROR bits */
    uint16_t receive_interrupt_longest;/* us */
    uint16_t receive_interrupt_full;  /* wraps */
} can_ecu_can_error_t;

static inline void can_ecu_can_error_pack(const can_ecu_can_error_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint32_t)m->last_error >> 24);
    d[1] = (uint8_t)((uint32_t)m->last_error >> 16);
    d[2] = (uint8_t)((uint32_t)m->last_error >> 8);
    d[3] = (uint8_t)m->last_error;
    d[4] = (uint8_t)((uint16_t)m->receive_interrupt_longest >> 8);
    d[5] = (uint8_t)m->receive_interrupt_longest;
    d[6] = (uint8_t)((uint16_t)m->receive_interrupt_full >> 8);
    d[7] = (uint8_t)m->receive_interrupt_full;
}

static inline void can_ecu_can_error_unpack(const uint8_t d[8], can_ecu_can_error_t *m)
{
    m->last_error = ((uint32_t)d[0] << 24) | ((uint32_t)d[1] << 16) | ((uint32_t)d[2] << 8) | d[3];
    m->receive_interrupt_longest = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->receive_interrupt_full = (uint16_t)(((uint16_t)d[6] << 8) | d[7]);
}

/* 0x718, from the ECU, every 1000 ms: lowest and highest counts since the start */
#define CAN_ID_ECU_PEDAL_RANGE 0x718u
typedef struct
{
    uint16_t apps1_low;
    uint16_t apps1_high;
    uint16_t apps2_low;
    uint16_t apps2_high;
} can_ecu_pedal_range_t;

static inline void can_ecu_pedal_range_pack(const can_ecu_pedal_range_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->apps1_low >> 8);
    d[1] = (uint8_t)m->apps1_low;
    d[2] = (uint8_t)((uint16_t)m->apps1_high >> 8);
    d[3] = (uint8_t)m->apps1_high;
    d[4] = (uint8_t)((uint16_t)m->apps2_low >> 8);
    d[5] = (uint8_t)m->apps2_low;
    d[6] = (uint8_t)((uint16_t)m->apps2_high >> 8);
    d[7] = (uint8_t)m->apps2_high;
}

static inline void can_ecu_pedal_range_unpack(const uint8_t d[8], can_ecu_pedal_range_t *m)
{
    m->apps1_low = (uint16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->apps1_high = (uint16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->apps2_low = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->apps2_high = (uint16_t)(((uint16_t)d[6] << 8) | d[7]);
}

/* 0x719, from the ECU, every 1000 ms: lowest and highest counts since the start */
#define CAN_ID_ECU_BRAKE_RANGE 0x719u
typedef struct
{
    uint16_t brake1_low;
    uint16_t brake1_high;
    uint16_t brake2_low;
    uint16_t brake2_high;
} can_ecu_brake_range_t;

static inline void can_ecu_brake_range_pack(const can_ecu_brake_range_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->brake1_low >> 8);
    d[1] = (uint8_t)m->brake1_low;
    d[2] = (uint8_t)((uint16_t)m->brake1_high >> 8);
    d[3] = (uint8_t)m->brake1_high;
    d[4] = (uint8_t)((uint16_t)m->brake2_low >> 8);
    d[5] = (uint8_t)m->brake2_low;
    d[6] = (uint8_t)((uint16_t)m->brake2_high >> 8);
    d[7] = (uint8_t)m->brake2_high;
}

static inline void can_ecu_brake_range_unpack(const uint8_t d[8], can_ecu_brake_range_t *m)
{
    m->brake1_low = (uint16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->brake1_high = (uint16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->brake2_low = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->brake2_high = (uint16_t)(((uint16_t)d[6] << 8) | d[7]);
}

/* 0x71A, from the ECU, every 1000 ms */
#define CAN_ID_ECU_SUPPLY 0x71Au
typedef struct
{
    uint16_t supply;                  /* mV */
    int16_t chip_temp;                /* 0.1 C */
    uint16_t supply_dips;
    uint8_t reset_cause;              /* top byte of RCC_CSR */
    bool valid;
} can_ecu_supply_t;

static inline void can_ecu_supply_pack(const can_ecu_supply_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->supply >> 8);
    d[1] = (uint8_t)m->supply;
    d[2] = (uint8_t)((uint16_t)m->chip_temp >> 8);
    d[3] = (uint8_t)m->chip_temp;
    d[4] = (uint8_t)((uint16_t)m->supply_dips >> 8);
    d[5] = (uint8_t)m->supply_dips;
    d[6] = (uint8_t)m->reset_cause;
    d[7] = (uint8_t)((m->valid ? 0x01u : 0u));
}

static inline void can_ecu_supply_unpack(const uint8_t d[8], can_ecu_supply_t *m)
{
    m->supply = (uint16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->chip_temp = (int16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->supply_dips = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->reset_cause = d[6];
    m->valid = (d[7] & 0x01u) != 0u;
}

/* 0x71B, from the ECU, every 1000 ms: wrap */
#define CAN_ID_ECU_LIMITER_COUNTS 0x71Bu
typedef struct
{
    uint16_t backoffs;
    uint16_t trips;
    uint16_t data_lost;
    uint16_t too_late;
} can_ecu_limiter_counts_t;

static inline void can_ecu_limiter_counts_pack(const can_ecu_limiter_counts_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->backoffs >> 8);
    d[1] = (uint8_t)m->backoffs;
    d[2] = (uint8_t)((uint16_t)m->trips >> 8);
    d[3] = (uint8_t)m->trips;
    d[4] = (uint8_t)((uint16_t)m->data_lost >> 8);
    d[5] = (uint8_t)m->data_lost;
    d[6] = (uint8_t)((uint16_t)m->too_late >> 8);
    d[7] = (uint8_t)m->too_late;
}

static inline void can_ecu_limiter_counts_unpack(const uint8_t d[8], can_ecu_limiter_counts_t *m)
{
    m->backoffs = (uint16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->trips = (uint16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->data_lost = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->too_late = (uint16_t)(((uint16_t)d[6] << 8) | d[7]);
}

/* 0x71C, from the ECU, every 1000 ms */
#define CAN_ID_ECU_LOGGER 0x71Cu
typedef struct
{
    uint32_t rows;
    uint16_t session;
    uint8_t rate;                     /* Hz */
    bool active;
    bool raw_on;
    bool files_open;
    bool card_ok;
} can_ecu_logger_t;

static inline void can_ecu_logger_pack(const can_ecu_logger_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint32_t)m->rows >> 24);
    d[1] = (uint8_t)((uint32_t)m->rows >> 16);
    d[2] = (uint8_t)((uint32_t)m->rows >> 8);
    d[3] = (uint8_t)m->rows;
    d[4] = (uint8_t)((uint16_t)m->session >> 8);
    d[5] = (uint8_t)m->session;
    d[6] = (uint8_t)m->rate;
    d[7] = (uint8_t)((m->active ? 0x01u : 0u) |
                     (m->raw_on ? 0x02u : 0u) |
                     (m->files_open ? 0x04u : 0u) |
                     (m->card_ok ? 0x08u : 0u));
}

static inline void can_ecu_logger_unpack(const uint8_t d[8], can_ecu_logger_t *m)
{
    m->rows = ((uint32_t)d[0] << 24) | ((uint32_t)d[1] << 16) | ((uint32_t)d[2] << 8) | d[3];
    m->session = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->rate = d[6];
    m->active = (d[7] & 0x01u) != 0u;
    m->raw_on = (d[7] & 0x02u) != 0u;
    m->files_open = (d[7] & 0x04u) != 0u;
    m->card_ok = (d[7] & 0x08u) != 0u;
}

/* 0x71D, from the ECU, every 1000 ms */
#define CAN_ID_ECU_LOGGER_RAW 0x71Du
typedef struct
{
    uint32_t records;
    uint16_t dropped;
    uint16_t most_waiting;
} can_ecu_logger_raw_t;

static inline void can_ecu_logger_raw_pack(const can_ecu_logger_raw_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint32_t)m->records >> 24);
    d[1] = (uint8_t)((uint32_t)m->records >> 16);
    d[2] = (uint8_t)((uint32_t)m->records >> 8);
    d[3] = (uint8_t)m->records;
    d[4] = (uint8_t)((uint16_t)m->dropped >> 8);
    d[5] = (uint8_t)m->dropped;
    d[6] = (uint8_t)((uint16_t)m->most_waiting >> 8);
    d[7] = (uint8_t)m->most_waiting;
}

static inline void can_ecu_logger_raw_unpack(const uint8_t d[8], can_ecu_logger_raw_t *m)
{
    m->records = ((uint32_t)d[0] << 24) | ((uint32_t)d[1] << 16) | ((uint32_t)d[2] << 8) | d[3];
    m->dropped = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->most_waiting = (uint16_t)(((uint16_t)d[6] << 8) | d[7]);
}

/* 0x71E, from the ECU, every 1000 ms */
#define CAN_ID_ECU_LOGGER_CARD 0x71Eu
typedef struct
{
    uint16_t write_errors;
    uint16_t card_retries;
    uint16_t event_rows;
    uint8_t last_error;
    uint8_t auto_stops;
} can_ecu_logger_card_t;

static inline void can_ecu_logger_card_pack(const can_ecu_logger_card_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint16_t)m->write_errors >> 8);
    d[1] = (uint8_t)m->write_errors;
    d[2] = (uint8_t)((uint16_t)m->card_retries >> 8);
    d[3] = (uint8_t)m->card_retries;
    d[4] = (uint8_t)((uint16_t)m->event_rows >> 8);
    d[5] = (uint8_t)m->event_rows;
    d[6] = (uint8_t)m->last_error;
    d[7] = (uint8_t)m->auto_stops;
}

static inline void can_ecu_logger_card_unpack(const uint8_t d[8], can_ecu_logger_card_t *m)
{
    m->write_errors = (uint16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->card_retries = (uint16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->event_rows = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->last_error = d[6];
    m->auto_stops = d[7];
}

/* 0x71F, from the ECU, every 1000 ms */
#define CAN_ID_ECU_FIRMWARE 0x71Fu
typedef struct
{
    uint32_t commit;                  /* first 8 digits in hexadecimal */
    uint32_t uptime;                  /* ms */
} can_ecu_firmware_t;

static inline void can_ecu_firmware_pack(const can_ecu_firmware_t *m, uint8_t d[8])
{
    d[0] = (uint8_t)((uint32_t)m->commit >> 24);
    d[1] = (uint8_t)((uint32_t)m->commit >> 16);
    d[2] = (uint8_t)((uint32_t)m->commit >> 8);
    d[3] = (uint8_t)m->commit;
    d[4] = (uint8_t)((uint32_t)m->uptime >> 24);
    d[5] = (uint8_t)((uint32_t)m->uptime >> 16);
    d[6] = (uint8_t)((uint32_t)m->uptime >> 8);
    d[7] = (uint8_t)m->uptime;
}

static inline void can_ecu_firmware_unpack(const uint8_t d[8], can_ecu_firmware_t *m)
{
    m->commit = ((uint32_t)d[0] << 24) | ((uint32_t)d[1] << 16) | ((uint32_t)d[2] << 8) | d[3];
    m->uptime = ((uint32_t)d[4] << 24) | ((uint32_t)d[5] << 16) | ((uint32_t)d[6] << 8) | d[7];
}

#endif
