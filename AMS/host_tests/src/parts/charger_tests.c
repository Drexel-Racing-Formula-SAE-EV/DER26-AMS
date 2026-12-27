/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: charge state, charger shutdown, charger command and driver edge cases.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

static void test_periods_and_driver_edge_cases(void){
    static CAN_HandleTypeDef hcan;
	static SPI_HandleTypeDef hspi;
	static GPIO_TypeDef cs_a;
	static GPIO_TypeDef cs_b;
    init_fake_app(); fill_nominal_pack(&app, 3.7f); app.board.canbus.hcan=&hcan; app.state=STATE_DISCARGE; fake_tick=123; tx_count=0; tx_free_level=3;
    run_one_canbus_task_iteration(&app); CHECK(fake_tick == 123u + CAN_ECU_FAST_PERIOD_MS);

    init_fake_app(); app.bms_state=true; fake_tick=100; run_one_error_task_iteration(&app); CHECK(fake_tick == 100u + (1000u / ERR_FREQ));

    fan_t fan={0}; uint32_t ccr=1234; static TIM_HandleTypeDef htim;
    CHECK(fan_init(&fan, NULL, &htim, 1000u, &ccr, 1) == 0);
    CHECK(set_fan_percent(&fan, NAN) == 0); CHECK(ccr == 0u && fan.duty_cycle == 0.0f);
    CHECK(set_fan_percent(&fan, INFINITY) == 0); CHECK(ccr == 0u && fan.duty_cycle == 0.0f);
    CHECK(set_fan_percent(&fan, -INFINITY) == 0); CHECK(ccr == 0u && fan.duty_cycle == 0.0f);
	fake_tim_pwm_start_status = HAL_ERROR;
	ccr = 1234u;
	CHECK(fan_init(&fan, NULL, &htim, 1000u, &ccr, 1) != 0);
	CHECK(fan.initialized == false);
	CHECK(fan.init_status == HAL_ERROR);
	CHECK(ccr == 0u);
	CHECK(set_fan_percent(&fan, 50.0f) != 0);
	fake_tim_pwm_start_status = HAL_OK;

	accumulator_t timer_acc;
	fake_tim_base_start_status = HAL_ERROR;
	accumulator_init(&timer_acc, &hspi, &cs_a, &cs_b, 1u, 2u, &htim);
	CHECK(timer_acc.delay_timer_ready == false);
	CHECK(timer_acc.delay_timer_status == HAL_ERROR);
	CHECK(timer_acc.smb_board.timer == NULL);
	fake_tim_base_start_status = HAL_OK;
	fake_adbms_init_status = CELL_TIMEOUT;
	accumulator_init(&timer_acc, &hspi, &cs_a, &cs_b, 1u, 2u, &htim);
	CHECK(timer_acc.delay_timer_ready == true);
	CHECK(timer_acc.smb_ready == false);
	CHECK(timer_acc.smb_init_status == CELL_TIMEOUT);
	fake_adbms_init_status = CELL_OK;
	accumulator_init(&timer_acc, &hspi, &cs_a, &cs_b, 1u, 2u, &htim);
	CHECK(timer_acc.delay_timer_ready == true);
	CHECK(timer_acc.delay_timer_status == HAL_OK);
	CHECK(timer_acc.smb_ready == true);
	CHECK(timer_acc.smb_init_status == CELL_OK);
	CHECK(timer_acc.smb_board.timer == &htim);
	fake_adbms_config_mismatch_mask = 0x0001u;
	accumulator_init(&timer_acc, &hspi, &cs_a, &cs_b, 1u, 2u, &htim);
	CHECK(timer_acc.smb_ready == false);
	CHECK(timer_acc.smb_init_status == CELL_ERROR);
	fake_adbms_config_mismatch_mask = 0u;
	fake_adbms_diag_status = CELL_TIMEOUT;
	accumulator_init(&timer_acc, &hspi, &cs_a, &cs_b, 1u, 2u, &htim);
	CHECK(timer_acc.smb_ready == false);
	CHECK(timer_acc.smb_init_status == CELL_TIMEOUT);
	fake_adbms_diag_status = CELL_OK;

	canbus_device_t cb = {0};
	CHECK(canbus_device_init(NULL, &hcan) == HAL_ERROR);
	fake_can_recover_status = HAL_ERROR;
	CHECK(canbus_device_init(&cb, &hcan) == HAL_ERROR);
	CHECK(cb.started == false);
	CHECK(cb.notification_active == false);
	fake_can_recover_status = HAL_OK;
	fake_can_notification_status = HAL_ERROR;
	CHECK(canbus_device_init(&cb, &hcan) == HAL_ERROR);
	CHECK(cb.started == true);
	CHECK(cb.notification_active == false);
	fake_can_notification_status = HAL_OK;
	CHECK(canbus_device_init(&cb, &hcan) == HAL_OK);
	CHECK(cb.started == true);
	CHECK(cb.notification_active == true);

	CHECK(canbus_send(NULL, CAN_ID_STD, AMS_LEGACY_TELEM_CAN_ID, (uint8_t[8]){0}) == HAL_ERROR);
	cb.hcan = NULL;
    CHECK(canbus_send(&cb, CAN_ID_STD, AMS_LEGACY_TELEM_CAN_ID, (uint8_t[8]){0}) == HAL_ERROR);
    cb.hcan = &hcan; CHECK(canbus_send(&cb, CAN_ID_STD, AMS_LEGACY_TELEM_CAN_ID, NULL) == HAL_ERROR);
}
