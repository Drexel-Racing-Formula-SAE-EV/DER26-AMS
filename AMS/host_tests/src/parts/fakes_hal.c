/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: fake state, FreeRTOS, HAL, SPI lock, heartbeat and lifecycle.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

GPIO_TypeDef dummy_gpio;
TIM_TypeDef tim3_inst, tim4_inst, tim5_inst;
static SPI_HandleTypeDef fake_topology_spi;
static TIM_HandleTypeDef fake_topology_timer;
app_data_t app;
/* The production manifest is defined in app.c, which is intentionally not
 * linked into this plug-in harness. Provide a stable host-only instance for
 * CLI/version tests that include cli_task.c directly. */
const ams_build_manifest_t ams_build_manifest = {
    .profile_name = "host-test",
    .git_commit = "host-test",
    .build_date = "Sep 05 2026",
    .build_time = "00:00:00",
    .estimator_model_revision = "host-test",
    .sop_model_revision = "host-test",
    .soh_model_revision = "host-test",
    .current_calibration_revision = "host-test",
    .can_contract_revision = "host-test",
    .threshold_revision = "host-test"
};
static uint32_t fake_tick = 0;
static bool fake_phased_diag_timing=false, fake_completing_diag_step=false;
static uint32_t fake_compact_diag_calls;
static GPIO_PinState bms_pin_state = GPIO_PIN_RESET;
static uint32_t tx_count = 0;
static struct { uint32_t ide, stdid, extid, dlc; uint8_t data[8]; } tx_log[AMS_HOST_TX_LOG_CAPACITY];
static uint32_t tx_free_level = 3;
static HAL_StatusTypeDef fake_can_add_tx_status = HAL_OK;
static uint32_t fake_can_add_tx_call_count = 0u;
static uint32_t fake_can_fail_on_call = 0u;
static uint32_t fake_can_advance_tick_per_tx_ms = 0u;
static uint32_t fake_can_mutate_after_tx_count = 0u;
static uint32_t fake_can_error = HAL_CAN_ERROR_NONE;
static HAL_StatusTypeDef fake_can_recover_status = HAL_OK;
static HAL_StatusTypeDef fake_can_notification_status = HAL_OK;
static HAL_StatusTypeDef fake_can_filter_status = HAL_OK;
static CAN_FilterTypeDef fake_can_filter_log[8];
static uint32_t fake_can_filter_count = 0u;
static char cli_capture[8192];
static size_t cli_capture_len = 0u;
static UART_HandleTypeDef cli_dummy_uart;
static CAN_RxHeaderTypeDef fake_rx_hdr;
static uint8_t fake_rx_data[8];
static HAL_StatusTypeDef fake_rx_status = HAL_OK;
static CAN_HandleTypeDef hil_fake_hcan;
static jmp_buf task_exit_jmp;
static int task_exit_after_delay_until = 0;
static int fake_mux_write_enable = 1;
static uint16_t fake_adc_read_counts[2] = {2048u, 2048u};
static HAL_StatusTypeDef fake_adc_read_statuses[2] = {HAL_OK, HAL_OK};
static uint32_t fake_adc_read_index = 0u;
static bool fake_adbms_use_custom_voltage_masks = false;
static uint16_t fake_adbms_updated_masks[ADBMS6830_MAX_TRACKED_ICS];
static uint16_t fake_adbms_pec_masks[ADBMS6830_MAX_TRACKED_ICS];
static HAL_StatusTypeDef fake_adbms_diag_status = HAL_OK;
static HAL_StatusTypeDef fake_adbms_start_conversion_status = HAL_OK;
static HAL_StatusTypeDef fake_adbms_read_cell_status = HAL_OK;
static HAL_StatusTypeDef fake_apm_init_status = HAL_OK;
static HAL_StatusTypeDef fake_apm_sample_status = HAL_OK;
static HAL_StatusTypeDef fake_apm_probe_status = HAL_OK;
static int32_t fake_apm_i1_raw = 1234;
static int16_t fake_apm_vb1_raw = 18000;
static adbms_string fake_apm_init_string = STRING_A;
static bool fake_apm_init_requested_reset = true;
static bool fake_apm_init_enabled_dividers = true;
static uint32_t fake_external_counter_note_calls = 0u;
static uint32_t fake_external_counter_increment_total = 0u;
static uint32_t fake_counter_resync_calls = 0u;
static uint16_t fake_adbms_config_mismatch_mask = 0u;
static uint16_t fake_adbms_delay_values_us[8];
static uint32_t fake_adbms_delay_calls = 0u;
static bool fake_adbms_delay_advances_tick = false;
static uint32_t fake_adbms_lock_depth = 0u;
static uint32_t fake_adbms_lock_max_depth = 0u;
static uint32_t fake_last_absolute_delay;
static uint32_t fake_absolute_delay_lock_depth;
static bool fake_adbms_iteration_exit_on_yield;
static uint32_t fake_adbms_unlocked_yields;
static HAL_StatusTypeDef fake_tim_base_start_status = HAL_OK;
static HAL_StatusTypeDef fake_tim_pwm_start_status = HAL_OK;
static HAL_StatusTypeDef fake_tim_ic_start_it_status = HAL_OK;
static HAL_StatusTypeDef fake_tim_ic_start_status = HAL_OK;
static uint32_t fake_tim_total_capture = 1000u;
static uint32_t fake_tim_high_capture = 500u;
static void (*critical_exit_hook)(void) = NULL;

static uint16_t adc_count_for_mcu_voltage(float v);
static uint16_t adc_count_for_sensor_voltage(float v);
static void fake_adc_set_two_read_sequence(uint16_t high_count, uint16_t low_count);
static void fake_adc_set_status_sequence(HAL_StatusTypeDef high_status, HAL_StatusTypeDef low_status);
static void fake_adbms_voltage_masks_full_update(void);
static void fake_adbms_voltage_masks_all_missing(bool pec_fail);
static void fake_adbms_voltage_masks_one_missing(uint8_t seg, uint8_t cell, bool pec_fail);
static void fake_adc_set_current_a(float current_a);
static void run_one_canbus_task_iteration(app_data_t *d);
static void run_one_adbms_task_iteration(app_data_t *d);
static void fill_nominal_pack(app_data_t *d, float base_v);
static void sil_publish_temp_state(app_data_t *d);
static void sil_expect_balancing_clear(const app_data_t *d);
static uint8_t sil_balance_pwm_duty(const app_data_t *d, uint8_t ic, uint8_t cell);
static void sil_prepare_cli_capture(void);
static void sil_run_can_charge_iteration(app_data_t *d, CAN_HandleTypeDef *hcan);

static void (*delay_test_hook)(void);
uint32_t osKernelGetTickCount(void){ return fake_tick; }
osStatus_t osDelay(uint32_t ticks){ fake_tick += ticks; if(delay_test_hook) delay_test_hook(); if(task_exit_after_delay_until && fake_adbms_lock_depth == 0u){ fake_last_absolute_delay = fake_tick; fake_absolute_delay_lock_depth = 0u; fake_adbms_unlocked_yields++; task_exit_after_delay_until = 0; longjmp(task_exit_jmp, 1); } return osOK; }
osStatus_t osDelayUntil(uint32_t ticks){ fake_last_absolute_delay = ticks; fake_absolute_delay_lock_depth = fake_adbms_lock_depth; uint32_t remaining = ticks - fake_tick; osStatus_t status = osErrorParameter; if(remaining != 0u && remaining < UINT32_C(0x80000000)){ fake_tick = ticks; status = osOK; } if(task_exit_after_delay_until){ task_exit_after_delay_until = 0; longjmp(task_exit_jmp, 1); } return status; }
BaseType_t xTaskCreate(TaskFunction_t fn, const char * const name, const configSTACK_DEPTH_TYPE stack, void * const arg, UBaseType_t prio, TaskHandle_t * const handle){ (void)fn;(void)name;(void)stack;(void)arg;(void)prio; if(handle) *handle=(TaskHandle_t)0x1; return pdPASS; }
TaskHandle_t xTaskCreateStatic(TaskFunction_t fn,
                               const char * const name,
                               const uint32_t stack_depth,
                               void * const arg,
                               UBaseType_t prio,
                               StackType_t * const stack_buffer,
                               StaticTask_t * const task_buffer)
{
    (void)name;
    (void)arg;
    (void)prio;
    if((fn == NULL) || (stack_depth == 0u) ||
       (stack_buffer == NULL) || (task_buffer == NULL))
    {
        return NULL;
    }
    return (TaskHandle_t)task_buffer;
}
void vTaskDelete(TaskHandle_t handle){ (void)handle; }

void vPortEnterCritical(void){}
void vPortExitCritical(void)
{
    if(critical_exit_hook != NULL)
    {
        void (*hook)(void) = critical_exit_hook;
        critical_exit_hook = NULL;
        hook();
    }
}

HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *hcan){ return hcan ? fake_can_recover_status : HAL_ERROR; }
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef *hcan){ return hcan ? fake_can_recover_status : HAL_ERROR; }
HAL_CAN_StateTypeDef HAL_CAN_GetState(const CAN_HandleTypeDef *hcan){ return hcan ? HAL_CAN_STATE_LISTENING : HAL_CAN_STATE_RESET; }
/* This legacy harness completes TX synchronously; asynchronous dispatch is
 * covered by unit/can_tx_regression_test.c. */
void HAL_CAN_IRQHandler(CAN_HandleTypeDef *hcan)
{
#if defined(AMS_HOST_WHEELS_UP_SIL)
    CAN_TypeDef *regs = hcan->Instance;
    if(!(regs->IER & CAN_IT_TX_MAILBOX_EMPTY)) return;
    uint32_t snapshot = regs->TSR;
    void (*callbacks[])(CAN_HandleTypeDef *) = {
        HAL_CAN_TxMailbox0CompleteCallback, HAL_CAN_TxMailbox1CompleteCallback,
        HAL_CAN_TxMailbox2CompleteCallback
    };
    for(unsigned i = 0u; i < 3u; ++i)
    {
        if(snapshot & (CAN_TSR_RQCP0 << (8u * i)))
        {
            regs->TSR &= ~(0xfu << (8u * i));
            callbacks[i](hcan);
        }
    }
#else
    (void)hcan;
#endif
}
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *hcan, uint32_t mailboxes){ (void)mailboxes; return hcan ? HAL_OK : HAL_ERROR; }
HAL_StatusTypeDef HAL_CAN_ResetError(CAN_HandleTypeDef *hcan){ if(!hcan) return HAL_ERROR; if(fake_can_recover_status == HAL_OK) fake_can_error = HAL_CAN_ERROR_NONE; return fake_can_recover_status; }
uint32_t HAL_CAN_GetError(const CAN_HandleTypeDef *hcan){ (void)hcan; return fake_can_error; }
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *hcan, uint32_t notif)
{
#if defined(AMS_HOST_WHEELS_UP_SIL)
    hcan->Instance->IER |= notif;
    for(unsigned i = 0u; i < 3u; ++i)
        if(hcan->Instance->sTxMailBox[i].TIR & CAN_TI0R_TXRQ)
            hcan->Instance->TSR &= ~(CAN_TSR_TME0 << i);
#else
    (void)notif;
#endif
    return hcan ? fake_can_notification_status : HAL_ERROR;
}
HAL_StatusTypeDef HAL_CAN_DeactivateNotification(CAN_HandleTypeDef *hcan, uint32_t notif){ (void)notif; return hcan ? HAL_OK : HAL_ERROR; }
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *hcan,
                                       const CAN_FilterTypeDef *filter)
{
    if((hcan == NULL) || (filter == NULL)) return HAL_ERROR;
    if(fake_can_filter_status != HAL_OK) return fake_can_filter_status;
    if(fake_can_filter_count < (sizeof(fake_can_filter_log) / sizeof(fake_can_filter_log[0]))) fake_can_filter_log[fake_can_filter_count] = *filter;
    fake_can_filter_count++;
    return HAL_OK;
}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef *hcan){ (void)hcan; return tx_free_level; }
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *hcan, const CAN_TxHeaderTypeDef *hdr, const uint8_t *data, uint32_t *mailbox){
    if(!hcan || !hdr || !data || tx_count >= AMS_HOST_TX_LOG_CAPACITY) return HAL_ERROR;
    fake_can_add_tx_call_count++;
    if(fake_can_add_tx_status != HAL_OK) return fake_can_add_tx_status;
    if((fake_can_fail_on_call != 0u) &&
       (fake_can_add_tx_call_count == fake_can_fail_on_call)) return HAL_ERROR;
    tx_log[tx_count].ide = hdr->IDE; tx_log[tx_count].stdid = hdr->StdId; tx_log[tx_count].extid = hdr->ExtId; tx_log[tx_count].dlc = hdr->DLC;
    memcpy(tx_log[tx_count].data, data, 8); if(mailbox) *mailbox=0; tx_count++;
    if((fake_can_mutate_after_tx_count != 0u) &&
       (tx_count == fake_can_mutate_after_tx_count))
    {
        for(uint8_t fan = 0u; fan < NFANS; fan++) app.board.fans[fan].duty_cycle = 100.0f;
        app.temp_warning = true;
        app.temp_fan_max = true;
        app.temp_charge_stop = true;
        app.temp_overtemp_pending = true;
        app.overtemp_fault = true;
        app.severe_overtemp_fault = true;
        app.fan_fault = true;
        app.temp_read_fault = true;
    }
    fake_tick += fake_can_advance_tick_per_tx_ms;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *hcan, uint32_t fifo, CAN_RxHeaderTypeDef *hdr, uint8_t data[]){
    (void)fifo; if(!hcan || !hdr || !data) return HAL_ERROR; *hdr = fake_rx_hdr; memcpy(data, fake_rx_data, 8); return fake_rx_status;
}
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t channel){ (void)channel; return htim ? fake_tim_pwm_start_status : HAL_ERROR; }
HAL_StatusTypeDef HAL_TIM_Base_Start(TIM_HandleTypeDef *htim){ return htim ? fake_tim_base_start_status : HAL_ERROR; }
HAL_StatusTypeDef HAL_TIM_IC_Start_IT(TIM_HandleTypeDef *htim, uint32_t channel){ (void)channel; return htim ? fake_tim_ic_start_it_status : HAL_ERROR; }
HAL_StatusTypeDef HAL_TIM_IC_Start(TIM_HandleTypeDef *htim, uint32_t channel){ (void)channel; return htim ? fake_tim_ic_start_status : HAL_ERROR; }
uint32_t HAL_TIM_ReadCapturedValue(const TIM_HandleTypeDef *htim, uint32_t channel){ (void)htim; return channel == TIM_CHANNEL_1 ? fake_tim_total_capture : fake_tim_high_capture; }
uint32_t HAL_GetTick(void){ return fake_tick; }
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    return port == BMS_OK_GPIO_Port && pin == BMS_OK_Pin ? bms_pin_state : GPIO_PIN_SET;
}
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state){ (void)port; (void)pin; bms_pin_state = state; }
void HAL_GPIO_TogglePin(GPIO_TypeDef *port, uint16_t pin){ (void)port; (void)pin; bms_pin_state = !bms_pin_state; }
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init){ (void)port; (void)init; }
static void cli_capture_append(const uint8_t *pData, uint16_t Size)
{
    if((pData == NULL) || (Size == 0u))
    {
        return;
    }

    size_t remaining = (sizeof(cli_capture) - 1u) - cli_capture_len;
    size_t n = (Size < remaining) ? (size_t)Size : remaining;
    if(n > 0u)
    {
        memcpy(&cli_capture[cli_capture_len], pData, n);
        cli_capture_len += n;
        cli_capture[cli_capture_len] = '\0';
    }
}

static void cli_capture_clear(void)
{
    cli_capture_len = 0u;
    cli_capture[0] = '\0';
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size, uint32_t Timeout){ (void)huart;(void)Timeout; cli_capture_append(pData, Size); return HAL_OK; }
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size){ (void)huart; cli_capture_append(pData, Size); return HAL_OK; }
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size){ (void)huart;(void)pData;(void)Size; return HAL_OK; }
uint32_t HAL_UART_GetError(const UART_HandleTypeDef *huart){ return huart ? huart->ErrorCode : HAL_UART_ERROR_NONE; }
static uint32_t fake_adbms_lock_entries;
void adbms_spi_lock(void)
{
    fake_adbms_lock_entries++;
    fake_adbms_lock_depth++;
    if(fake_adbms_lock_depth > fake_adbms_lock_max_depth)
    {
        fake_adbms_lock_max_depth = fake_adbms_lock_depth;
    }
}

static bool fake_spi_cli_lock_available = true;
bool adbms_spi_cli_try_lock(void)
{
    if(!fake_spi_cli_lock_available)
    {
        return false;
    }
    adbms_spi_lock();
    return true;
}

void adbms_spi_unlock(void)
{
    assert(fake_adbms_lock_depth > 0u);
    fake_adbms_lock_depth--;
}

void ams_current_window_lock(void)
{
}

void ams_current_window_unlock(void)
{
}

void set_bms(bool state){
    if(state && (app.bms_output_inhibit || ams_safety_panic_active())){
        app.bms_output_block_count++;
        app.bms_state = false;
        HAL_GPIO_WritePin(BMS_OK_GPIO_Port, BMS_OK_Pin, GPIO_PIN_RESET);
        return;
    }
    app.bms_state = state;
    HAL_GPIO_WritePin(BMS_OK_GPIO_Port, BMS_OK_Pin, state ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

uint32_t ams_heartbeat_timeout_ms(ams_heartbeat_id_t id)
{
    switch(id)
    {
        case AMS_HEARTBEAT_ADBMS: return AMS_HEARTBEAT_ADBMS_TIMEOUT_MS;
        case AMS_HEARTBEAT_CURRENT: return AMS_HEARTBEAT_CURRENT_TIMEOUT_MS;
        case AMS_HEARTBEAT_TEMP: return AMS_HEARTBEAT_TEMP_TIMEOUT_MS;
        case AMS_HEARTBEAT_CAN: return AMS_HEARTBEAT_CAN_TIMEOUT_MS;
        case AMS_HEARTBEAT_LOGGER: return AMS_HEARTBEAT_LOGGER_TIMEOUT_MS;
        case AMS_HEARTBEAT_IMD: return AMS_HEARTBEAT_IMD_TIMEOUT_MS;
        case AMS_HEARTBEAT_FAN: return AMS_HEARTBEAT_FAN_TIMEOUT_MS;
        default: return 0u;
    }
}

const char *ams_heartbeat_name(ams_heartbeat_id_t id)
{
    switch(id)
    {
        case AMS_HEARTBEAT_ADBMS: return "adbms";
        case AMS_HEARTBEAT_CURRENT: return "current";
        case AMS_HEARTBEAT_TEMP: return "temp";
        case AMS_HEARTBEAT_CAN: return "can";
        case AMS_HEARTBEAT_LOGGER: return "logger";
        case AMS_HEARTBEAT_IMD: return "imd";
        case AMS_HEARTBEAT_FAN: return "fan";
        default: return "unknown";
    }
}


const char *ams_adbms_state_str(ams_adbms_state_t state)
{
    switch(state)
    {
        case AMS_ADBMS_STATE_OFFLINE: return "offline";
        case AMS_ADBMS_STATE_WAKING: return "waking";
        case AMS_ADBMS_STATE_IDENTIFIED: return "identified";
        case AMS_ADBMS_STATE_CONFIGURING: return "configuring";
        case AMS_ADBMS_STATE_MEASURING: return "measuring";
        case AMS_ADBMS_STATE_READY_REDUNDANT: return "ready_redundant";
        case AMS_ADBMS_STATE_READY_C_ONLY_DEGRADED: return "ready_c_only";
        case AMS_ADBMS_STATE_FAULTED: return "faulted";
        case AMS_ADBMS_STATE_RECOVERING: return "recovering";
        default: return "unknown";
    }
}

const char *ams_adbms_state_reason_str(ams_adbms_state_reason_t reason)
{
    switch(reason)
    {
        case AMS_ADBMS_STATE_REASON_BOOT: return "boot";
        case AMS_ADBMS_STATE_REASON_SCAN_BEGIN: return "scan_begin";
        case AMS_ADBMS_STATE_REASON_IDENTITY_OK: return "identity_ok";
        case AMS_ADBMS_STATE_REASON_CONFIG_OK: return "config_ok";
        case AMS_ADBMS_STATE_REASON_MEASUREMENT_OK: return "measurement_ok";
        case AMS_ADBMS_STATE_REASON_FAULT_ACTIVE: return "fault_active";
        case AMS_ADBMS_STATE_REASON_RECOVERY_REQUEST: return "recovery_request";
        case AMS_ADBMS_STATE_REASON_RECOVERY_RESULT: return "recovery_result";
        default: return "unknown";
    }
}

void ams_adbms_transition_state(app_data_t *d,
                                ams_adbms_state_t next,
                                ams_adbms_state_reason_t reason,
                                uint32_t now)
{
    if(d == NULL) return;
    ams_adbms_state_t previous = d->adbms_lifecycle_state;
    if(previous == next)
    {
        d->adbms_lifecycle_reason = reason;
        return;
    }
    d->adbms_lifecycle_previous_state = previous;
    d->adbms_lifecycle_state = next;
    d->adbms_lifecycle_reason = reason;
    d->adbms_lifecycle_last_transition_tick = now;
    if(d->adbms_lifecycle_transition_count != UINT32_MAX)
    {
        d->adbms_lifecycle_transition_count++;
    }
    ams_fault_log_event(AMS_FAULT_LOG_ADBMS_STATE_TRANSITION,
                        (uint16_t)reason,
                        (((uint32_t)previous & 0xFFu) << 8u) |
                            ((uint32_t)next & 0xFFu),
                        d->adbms_fault_active_mask);
}

void ams_heartbeat_init(app_data_t *d, uint32_t now)
{
    if(d == NULL) return;
    memset(&d->heartbeat, 0, sizeof(d->heartbeat));
    d->heartbeat.boot_tick = now;
    for(uint8_t i = 0u; i < (uint8_t)AMS_HEARTBEAT_COUNT; i++)
    {
        d->heartbeat.last_tick[i] = now;
    }
    d->task_heartbeat_fault = false;
    d->logger_heartbeat_fault = false;
    d->heartbeat_stale_mask = 0u;
    d->heartbeat_seen_mask = 0u;
}

void ams_heartbeat_kick(app_data_t *d, ams_heartbeat_id_t id, uint32_t now)
{
    if((d == NULL) || ((unsigned)id >= AMS_HEARTBEAT_COUNT)) return;
    d->heartbeat.last_tick[id] = now;
    if(d->heartbeat.count[id] != UINT32_MAX) d->heartbeat.count[id]++;
    d->heartbeat.seen_mask |= AMS_HEARTBEAT_BIT(id);
    d->heartbeat_seen_mask = d->heartbeat.seen_mask;
}

uint16_t ams_heartbeat_update(app_data_t *d, uint32_t now)
{
    uint16_t stale = 0u;
    if(d == NULL) return 0u;
    bool grace = (now - d->heartbeat.boot_tick) < AMS_HEARTBEAT_STARTUP_GRACE_MS;
    for(uint8_t i = 0u; i < (uint8_t)AMS_HEARTBEAT_COUNT; i++)
    {
        uint16_t bit = AMS_HEARTBEAT_BIT(i);
        uint32_t timeout_ms = ams_heartbeat_timeout_ms((ams_heartbeat_id_t)i);
        if((d->heartbeat.seen_mask & bit) == 0u)
        {
            if(!grace) stale |= bit;
        }
        else if((now - d->heartbeat.last_tick[i]) > timeout_ms)
        {
            stale |= bit;
        }
    }
    d->heartbeat.stale_mask = stale;
    d->heartbeat.safety_stale_mask = (uint16_t)(stale & AMS_HEARTBEAT_SAFETY_MASK);
    d->heartbeat.logger_stale_mask = (uint16_t)(stale & AMS_HEARTBEAT_LOGGER_MASK);
    d->heartbeat_stale_mask = d->heartbeat.stale_mask;
    d->heartbeat_seen_mask = d->heartbeat.seen_mask;
    d->task_heartbeat_fault = (d->heartbeat.safety_stale_mask != 0u);
    d->logger_heartbeat_fault = (d->heartbeat.logger_stale_mask != 0u);
    return stale;
}

// External driver stubs used by accumulator/CLI paths
static HAL_StatusTypeDef fake_adbms_init_status = HAL_OK;
static HAL_StatusTypeDef fake_adbms_wrcfgb_status = HAL_OK;
static HAL_StatusTypeDef fake_adbms_wrpwm_status = HAL_OK;
static HAL_StatusTypeDef fake_adbms_balance_verify_status = HAL_OK;
static bool fake_balance_verify_cooperative_wait;
