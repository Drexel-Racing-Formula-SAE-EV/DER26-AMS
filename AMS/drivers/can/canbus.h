/**
 * @file canbus.h
 * @brief DER26 AMS bxCAN transport, RX buffering, and asynchronous TX service.
 */
#ifndef __CANBUS_H_
#define __CANBUS_H_

#include <stdbool.h>
#include <stdint.h>

#include "cmsis_os.h"
#include "stm32f7xx_hal.h"
#include "drivers/can/can_tx_scheduler.h"

#define DATALEN 8

/* CAN1 owns filter banks 0..13. CAN2, if ever enabled, starts at bank 14. */
#define CANBUS_SLAVE_FILTER_START 14u
#define CANBUS_RX_QUEUE_DEPTH 96u
/* Keep the physical BOFF sliding-window storage explicit in the transport
 * header; canbus.c compile-checks this against the application policy limit. */
#define CANBUS_BUSOFF_WINDOW_SLOTS 3u

#if CANBUS_RX_QUEUE_DEPTH < 2u
#error "CANBUS_RX_QUEUE_DEPTH must be at least 2"
#endif

/* DER26-CAN-V4 standard-data diagnostic feedback from ECU to AMS. It is
 * observability only and may never be required to assert BMS_OK. */
#define AMS_ECU_DIAG_FEEDBACK_CAN_ID 0x6F0u
#define AMS_ECU_DIAG_FEEDBACK_DLC    8u
#define AMS_ECU_DIAG_FEEDBACK_VERSION 1u

/* Encoded-frame build buffer. The CAN task is the only producer. */
#define CANBUS_TX_BUILD_MAX_FRAMES AMS_CAN_TX_DETAIL_MAX_FRAMES

typedef struct app_data_t app_data_t;

typedef struct {
    uint32_t id;
    uint32_t ide;
    uint32_t rtr;
    uint32_t dlc;
    uint32_t tick;
    uint8_t data[DATALEN];
} canbus_packet_t;

typedef struct {
    uint32_t id;
    uint32_t tick;
    uint8_t ide;
    uint8_t rtr;
    uint8_t dlc;
    uint8_t data[DATALEN];
} canbus_rx_frame_t;

typedef enum {
    CANBUS_TX_BUILD_NONE = 0,
    CANBUS_TX_BUILD_CRITICAL,
    CANBUS_TX_BUILD_PROTECTED,
    CANBUS_TX_BUILD_DETAIL,
    CANBUS_TX_BUILD_TUNING
} canbus_tx_build_kind_t;

typedef enum {
    CANBUS_TX_TAG_NONE = 0,
    CANBUS_TX_TAG_CHARGER_NORMAL,
    CANBUS_TX_TAG_CHARGER_SHUTDOWN
} canbus_tx_source_tag_t;

typedef enum {
    CANBUS_TX_MB_FREE = 0,
    /* RESERVED is a deliberately brief software-owned transition used after
     * HAL has selected a mailbox but before the scheduler token is committed
     * as LOADED. TX-mailbox interrupts are masked during this transition, so
     * callbacks cannot observe half-written metadata. */
    CANBUS_TX_MB_RESERVED,
    CANBUS_TX_MB_LOADED,
    CANBUS_TX_MB_ABORT_REQUESTED
} canbus_tx_mailbox_state_t;

typedef struct {
    canbus_tx_mailbox_state_t state;
    ams_can_tx_token_t token;
    uint32_t can_id;
    uint32_t loaded_tick;
    ams_can_tx_class_t tx_class;
    uint16_t source_tag;
    uint32_t request_id;
    uint32_t controller_epoch;
} canbus_tx_mailbox_meta_t;

typedef enum {
    CANBUS_TX_RUNNING = 0,
    CANBUS_TX_SETTLING,
    CANBUS_TX_REFRESH
} canbus_tx_phase_t;

typedef struct {
    bool active;
    canbus_tx_build_kind_t kind;
    uint32_t generation;
    uint32_t publish_tick;
    uint16_t required_count;
    uint16_t source_tag;
    uint32_t request_id;
    uint16_t frame_count;
    uint32_t controller_epoch;
} canbus_tx_builder_t;

typedef struct {
    CAN_HandleTypeDef *hcan;
    CAN_TxHeaderTypeDef tx_header;
    uint32_t tx_mailbox;

    canbus_packet_t rx_packet;
    canbus_rx_frame_t rx_queue[CANBUS_RX_QUEUE_DEPTH];
    volatile uint16_t rx_queue_head;
    volatile uint16_t rx_queue_tail;
    volatile uint16_t rx_queue_high_water;
    uint16_t tx_aux_most;           /* canbus_tx_aux(), for the log */
    uint32_t tx_aux_full_count;     /* refused, the sender tries again */
    volatile uint32_t rx_isr_count;
    volatile uint32_t rx_processed_count;
    volatile uint32_t rx_filtered_count;
    volatile uint32_t rx_remote_reject_count;
    volatile uint32_t rx_malformed_count;
    volatile uint32_t rx_fifo_overrun_count;
    volatile uint32_t rx_queue_drop_count;
    volatile uint32_t rx_hal_error_count;
    volatile uint32_t rx_feedback_count;
    uint32_t rx_queue_drop_reported;
    uint32_t rx_hal_error_reported;
    uint32_t rx_fifo_overrun_reported;

    uint8_t ecu_feedback_version;
    uint8_t ecu_feedback_protected_sequence;
    uint8_t ecu_feedback_snapshot_sequence;
    uint8_t ecu_feedback_flags;
    uint16_t ecu_feedback_rx_diag;
    uint16_t ecu_feedback_uptime_counter;
    uint32_t ecu_feedback_last_tick;

    ams_can_tx_scheduler_t tx_scheduler;
    canbus_tx_builder_t tx_builder;
    canbus_tx_mailbox_meta_t tx_mailbox_meta[3];
    volatile bool tx_pump_busy;
    volatile bool tx_kick_pending;
    volatile canbus_tx_phase_t tx_phase;
    uint32_t settlement_start_tick;
    bool settlement_timed;
    uint32_t tx_stall_count;
    uint32_t tx_settlement_timeout_count;
    uint32_t tx_max_residence_ms;
    uint32_t tx_authority_expiry_count;
    volatile bool tx_latched_inhibit;
    volatile bool error_isr_pending;
    volatile uint32_t error_isr_code;
    /* First physical BOFF event is timestamped and state-classified in the
     * ISR. Task-side polling consumes this metadata; it must never invent the
     * safety deadline from a later 10 Hz observation time. */
    /* Physical BOFF events are sequenced at shared CAN IRQ entry.
     * Task code consumes the sequence delta, so clustered BOFF transitions
     * cannot collapse into one pending boolean. */
    volatile uint32_t busoff_event_sequence;
    uint32_t busoff_event_consumed_sequence;
    /* Compatibility/observability flag only; event identity is the sequence. */
    volatile bool busoff_event_pending;
    volatile uint32_t busoff_event_tick;
    volatile uint8_t busoff_event_state;
    volatile uint32_t busoff_recent_ticks[CANBUS_BUSOFF_WINDOW_SLOTS];
    uint32_t tx_generation_counter;
    /* Completion callbacks and the ISR-side TX pump update these counters while
     * CAN task/CLI code observes them. Keep ISR-written scalar diagnostics
     * volatile; scheduler/mailbox compound state remains critical-section owned. */
    volatile uint32_t tx_hal_load_error_count;
    uint32_t tx_hal_load_error_reported;
    volatile uint32_t tx_hal_load_error_critical_count;
    uint32_t tx_hal_load_error_critical_reported;
    volatile uint32_t tx_hal_load_error_protected_count;
    uint32_t tx_hal_load_error_protected_reported;
    volatile uint32_t tx_hal_load_error_detail_count;
    uint32_t tx_hal_load_error_detail_reported;
    volatile uint32_t tx_charger_normal_load_error_count;
    uint32_t tx_charger_normal_load_error_reported;
    volatile uint32_t tx_charger_shutdown_load_error_count;
    uint32_t tx_charger_shutdown_load_error_reported;
    volatile uint16_t tx_last_hal_load_error_source_tag;
    volatile ams_can_tx_class_t tx_last_hal_load_error_class;
    volatile uint32_t tx_complete_count;
    volatile uint32_t tx_abort_request_count;
    volatile uint32_t tx_abort_complete_count;
    volatile uint32_t tx_abort_race_complete_count;
    volatile uint32_t tx_abort_request_fail_count;
    volatile uint32_t tx_unexpected_callback_count;
    volatile uint32_t tx_pump_kick_count;
    volatile uint32_t tx_pump_deferred_kick_count;
    volatile uint32_t tx_irq_mask_error_count;
    uint32_t tx_irq_mask_error_reported;

    /* Publication/build failures are separate from bus congestion. A full
     * detail build buffer is an explicit source-side capacity failure and
     * must never look like normal snapshot supersession. */
    uint32_t tx_build_overflow_count;
    uint32_t tx_build_detail_overflow_count;
    uint32_t tx_build_class_reject_count;
    uint32_t tx_build_commit_reject_count;

    uint32_t tx_recovery_epoch_count;
    volatile uint32_t busoff_window_start_tick;
    volatile uint8_t busoff_window_count;

    HAL_StatusTypeDef init_status;
    HAL_StatusTypeDef start_status;
    HAL_StatusTypeDef notification_status;
    bool started;
    bool notification_active;
} canbus_device_t;

HAL_StatusTypeDef canbus_device_init(canbus_device_t *dev, CAN_HandleTypeDef *hcan);
HAL_StatusTypeDef canbus_configure_rx_filters(CAN_HandleTypeDef *hcan);
uint16_t canbus_rx_queue_count(const canbus_device_t *dev);
uint32_t canbus_process_rx_queue(canbus_device_t *dev, app_data_t *data, uint32_t max_frames);
void canbus_poll_errors(canbus_device_t *dev, app_data_t *data);
/* Record one physical-equivalent bus-off safety event. The HAL error ISR and
 * controlled bench fault injection share this path so event tick/state,
 * authority revocation, immediate fail-low policy, and TX suspension cannot
 * drift apart. Task-context poll/recovery still performs counters/logging and
 * controller-epoch settlement. */
void canbus_record_busoff_event(canbus_device_t *dev, app_data_t *data,
                                uint32_t event_tick, uint8_t event_state);
/* Called directly from CAN1_SCE_IRQHandler before the HAL handler. This is
 * the physical BOFF identity source; HAL ErrorCode is sticky and is therefore
 * not used to decide whether a new bus-off transition occurred. */
void canbus_sce_irq_note(CAN_HandleTypeDef *hcan);
/* Service recovery commits transport and application CAN-safety state in one
 * critical transaction. Passing app data prevents a post-return CLI cleanup
 * from erasing a newly arrived physical BOFF event. */
HAL_StatusTypeDef canbus_recover(canbus_device_t *dev, app_data_t *data);
const char *canbus_error_str(uint32_t err);

/* Task-context asynchronous TX publication API. No function below waits for
 * wire serialization. canbus_tx_build_append() only encodes into fixed RAM;
 * commit publishes ACTIVE/PENDING scheduler state and primes bxCAN. */
HAL_StatusTypeDef canbus_tx_build_begin(canbus_device_t *dev,
                                        canbus_tx_build_kind_t kind,
                                        uint32_t generation,
                                        uint32_t publish_tick,
                                        uint16_t source_tag);
HAL_StatusTypeDef canbus_tx_build_append(canbus_device_t *dev,
                                         uint32_t ide,
                                         uint32_t id,
                                         const uint8_t payload[8]);
HAL_StatusTypeDef canbus_tx_build_commit(canbus_device_t *dev,
                                         uint16_t required_count);
void canbus_tx_build_cancel(canbus_device_t *dev);
void canbus_tx_kick(canbus_device_t *dev);
/* Any task: queue one lowest-priority standard frame. False when full. */
bool canbus_tx_fast(canbus_device_t *dev, uint32_t id, const uint8_t data[8]);
bool canbus_tx_aux(canbus_device_t *dev, uint32_t id, const uint8_t data[8]);
void canbus_irq_handler(CAN_HandleTypeDef *hcan);
void canbus_tx_note_busoff(canbus_device_t *dev);
/* Returns false until hardware bus-off and old mailbox ownership have settled.
 * On success, TX stays suspended for a fresh task-side publication. */
bool canbus_tx_note_recovered(canbus_device_t *dev);
/* CAN task only, after fresh charger/protected state is rebuilt; this resumes
 * transport but does not itself establish CAN safety authority. */
void canbus_tx_resume_after_refresh(canbus_device_t *dev);
uint32_t canbus_tx_next_generation(canbus_device_t *dev);

#endif /* __CANBUS_H_ */
