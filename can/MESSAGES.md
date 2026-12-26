# CAN messages between the AMS and the ECU, and from the ECU for a logger

Written by `Tools/can_messages.py` from `messages.toml`. Do not change it here. 11-bit ids, 8 bytes, high byte first. `3.4` is byte 3, bit 4.

## 0x680 status

From the AMS, every 100 ms. Too old after 1000 ms. A repeated sequence does not count as new.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | version | u8 | 1 |
| 1 | sequence | u8 | +1 for each group 0x680 to 0x68B |
| 2 | state | u8 | app_state_t of the AMS |
| 3.0 | bms_ok | bit |  |
| 3.1 | bms_inhibited | bit |  |
| 3.2 | hard_fault | bit |  |
| 3.3 | soft_fault | bit |  |
| 3.4 | voltage_valid | bit |  |
| 3.5 | current_valid | bit | for 0x681 and 0x68C |
| 3.6 | temp_valid | bit |  |
| 3.7 | can_fault | bit |  |
| 4.0 | voltage_fault | bit |  |
| 4.1 | temp_fault | bit |  |
| 4.2 | current_fault | bit |  |
| 4.4 | charger_fault | bit |  |
| 4.5 | adbms_diag_fault | bit |  |
| 4.6 | task_heartbeat_fault | bit |  |
| 4.7 | log_heartbeat_fault | bit |  |
| 5 | voltage_reason | u8 | voltage_fault_reason_t |
| 6 | temp_reason | u8 | temp_fault_reason_t |
| 7 | current_reason | u8 | current_fault_reason_t |

## 0x681 electrical

From the AMS, every 100 ms. Too old after 1000 ms. The measured current limit of the ECU uses it for 400 ms at most.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | pack_voltage | u16 | 0.1 V |
| 2 | pack_current | i16 | 0.1 A, average of 100 ms, discharge is positive |
| 4 | min_cell | u16 | mV |
| 6 | max_cell | u16 | mV |

## 0x682 thermal

From the AMS, every 100 ms. Too old after 1000 ms. Temperatures are -32768 when they are not valid.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | max_temp | i16 | 0.1 C |
| 2 | min_temp | i16 | 0.1 C |
| 4 | avg_temp | i16 | 0.1 C |
| 6 | max_fan | u8 | % |
| 7.0 | temp_warning | bit |  |
| 7.1 | fan_max | bit |  |
| 7.2 | charge_stop | bit |  |
| 7.3 | overtemp_pending | bit |  |
| 7.4 | overtemp | bit |  |
| 7.5 | severe_overtemp | bit |  |
| 7.6 | fan_fault | bit |  |
| 7.7 | temp_read_fault | bit | or the temperatures are not valid |

## 0x683 health

From the AMS, every 100 ms. Too old after 1000 ms. Where the highest and lowest cell and the hottest sensor are, counted from 0.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | max_cell_segment | u8 |  |
| 1 | max_cell_index | u8 |  |
| 2 | min_cell_segment | u8 |  |
| 3 | min_cell_index | u8 |  |
| 4 | max_temp_segment | u8 |  |
| 5 | max_temp_index | u8 |  |
| 6 | usable_cells | u8 |  |
| 7 | usable_temps | u8 |  |

## 0x684 discharge_limit

From the AMS, every 100 ms. Too old after 1000 ms. 0x684 to 0x687 count only together, with the same counter.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.4 | version | u4 | 2 |
| 0.0 | counter | u4 |  |
| 1.0 | valid | bit |  |
| 1.1 | authority_valid | bit |  |
| 1.2 | capacity_prior | bit |  |
| 1.3 | resistance_prior | bit |  |
| 1.4 | ambient_proxy | bit |  |
| 1.5 | slewed | bit |  |
| 1.6 | direction_inhibit | bit |  |
| 1.7 | fallback | bit |  |
| 2 | current | u16 | 0.1 A |
| 4 | power | u16 | 10 W |
| 6.4 | binding | u4 | ams_sop_binding_t: what limits |
| 6.0 | segment | u4 | 15 = none |
| 7 | checksum | crc |  |

## 0x685 charge_limit

From the AMS, every 100 ms. Too old after 1000 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.4 | version | u4 | 2 |
| 0.0 | counter | u4 |  |
| 1.0 | valid | bit |  |
| 1.1 | authority_valid | bit |  |
| 1.2 | capacity_prior | bit |  |
| 1.3 | resistance_prior | bit |  |
| 1.4 | ambient_proxy | bit |  |
| 1.5 | slewed | bit |  |
| 1.6 | direction_inhibit | bit |  |
| 1.7 | fallback | bit |  |
| 2 | current | u16 | 0.1 A |
| 4 | power | u16 | 10 W |
| 6.4 | binding | u4 | ams_sop_binding_t: what limits |
| 6.0 | segment | u4 | 15 = none |
| 7 | checksum | crc |  |

## 0x686 health_estimate

From the AMS, every 100 ms. Too old after 1000 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.4 | version | u4 |  |
| 0.0 | counter | u4 |  |
| 1 | capacity | u8 | % |
| 2 | capacity_lower | u8 | % |
| 3 | resistance_growth | u8 | 0.01, upper bound, 1 = new |
| 4 | combined | u8 | % |
| 5.7 | capacity_valid | bit |  |
| 5.0 | capacity_confidence | u7 | % |
| 6.7 | resistance_valid | bit |  |
| 6.0 | resistance_confidence | u7 | % |
| 7 | checksum | crc |  |

## 0x687 envelope

From the AMS, every 100 ms. Too old after 1000 ms. Constant current that is possible for 0.1, 10 and 30 s.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.4 | version | u4 |  |
| 0.0 | counter | u4 |  |
| 1 | discharge_100ms | u8 | A |
| 2 | discharge_10s | u8 | A |
| 3 | discharge_30s | u8 | A |
| 4 | charge_100ms | u8 | A |
| 5 | charge_10s | u8 | A |
| 6 | charge_30s | u8 | A |
| 7 | checksum | crc |  |

## 0x688 mission_request

From the ECU. Too old after 250 ms. The AMS can read it, the ECU does not send it today.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.4 | version | u4 | 1 |
| 0.0 | counter | u4 |  |
| 1 | profile | u8 | ams_mission_profile_t |
| 2.0 | stationary | bit |  |
| 7 | checksum | crc |  |

## 0x689 strategy

From the AMS, every 100 ms. Information only.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.4 | version | u4 |  |
| 0.0 | counter | u4 |  |
| 1.0 | mission_profile | u2 |  |
| 1.2 | mission_horizon | u2 |  |
| 1.4 | thermal_ready | bit |  |
| 1.5 | fuse_authority_valid | bit |  |
| 1.6 | limp | bit |  |
| 1.7 | mission_fallback | bit |  |
| 2 | fuse_use | u8 | % |
| 3 | min_core_temp | u8 | C, offset -40 |
| 4 | energy_to_target | u16 | 0.1 Wh |
| 6 | r0_progress | u8 | % |
| 7 | checksum | crc |  |

## 0x68A bindings

From the AMS, every 100 ms. Information only. What limits the current and in which segment, for 0.1, 10 and 30 s.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.4 | version | u4 |  |
| 0.0 | counter | u4 |  |
| 1.4 | discharge_100ms | u4 |  |
| 1.0 | discharge_10s | u4 |  |
| 2.4 | discharge_30s | u4 |  |
| 2.0 | charge_100ms | u4 |  |
| 3.4 | charge_10s | u4 |  |
| 3.0 | charge_30s | u4 |  |
| 4.4 | discharge_segment_100ms | u4 |  |
| 4.0 | discharge_segment_10s | u4 |  |
| 5.4 | discharge_segment_30s | u4 |  |
| 5.0 | charge_segment_100ms | u4 |  |
| 6.4 | charge_segment_10s | u4 |  |
| 6.0 | charge_segment_30s | u4 |  |
| 7 | checksum | crc |  |

## 0x68B current_source

From the AMS, every 100 ms. Information only.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | source | u8 | 0 none, 1 DHAB, 2 ADBMS2950 |
| 1 | quality | u8 | 0 none, 1 not calibrated, 2 calibrated, 3 calibrated with a second sensor |
| 2 | boundary | u8 | 1 = valid |
| 3 | epoch | u8 | 1 |
| 4 | sequence | u16 | low half of the sample counter |
| 6 | sample_age | u16 | ms |

## 0x68C fast_current

From the AMS, every 20 ms. Too old after 100 ms. After every sample of the current sensor. Average and RMS only in builds with the sample stream, else 0.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | current | i16 | 0.1 A, discharge is positive |
| 2.0 | valid | bit |  |
| 2.1 | average_valid | bit |  |
| 3 | sequence | u8 |  |
| 4 | average | i16 | 0.1 A, of the last 20 ms |
| 6 | rms | u16 | 0.1 A, of the last 20 ms |

## 0x700 ecu_pedals

From the ECU, every 10 ms. Raw sensor counts.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | apps1 | u16 |  |
| 2 | apps2 | u16 |  |
| 4 | brake1 | u16 |  |
| 6 | brake2 | u16 |  |

## 0x701 ecu_torque_steps

From the ECU, every 10 ms. Torque of the last calculation after each step.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | after_pedal | i16 | 0.1 Nm |
| 2 | after_inverter | i16 | 0.1 Nm |
| 4 | after_ceiling | i16 | 0.1 Nm |
| 6 | after_ramp | i16 | 0.1 Nm |

## 0x702 ecu_torque_sent

From the ECU, every 10 ms. Set_by and the lowered bits have the numbers of torque_by_t.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | after_battery | i16 | 0.1 Nm |
| 2 | sent | i16 | 0.1 Nm |
| 4 | set_by | u8 |  |
| 5 | clamp_reason | u8 |  |
| 6 | lowered_by | u16 | one bit for each step that lowered it since the last message |

## 0x703 ecu_state

From the ECU, every 20 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | throttle | u8 | % |
| 1 | brake | u8 | % |
| 2.0 | ready_state | u4 | 0 waits for high voltage, 1 for the button to be released, 2 for the start conditions, 3 buzzer, 4 ready to drive |
| 2.4 | battery_state | u4 | ecu_battery_authority_state_t |
| 3.0 | firmware_ok | bit |  |
| 3.1 | inverter_enable | bit |  |
| 3.2 | inverter_power | bit |  |
| 3.3 | brake_light | bit |  |
| 3.4 | ready_brake_applied | bit |  |
| 3.5 | lift_pedal | bit |  |
| 3.6 | pedal_unproven | bit |  |
| 3.7 | pedal_warning | bit |  |
| 4.0 | brake_warning | bit |  |
| 4.1 | hv_bms_warning | bit |  |
| 4.2 | ready_button | bit |  |
| 4.3 | tsal | bit |  |
| 4.4 | inverter_ok_pin | bit |  |
| 4.5 | imd_pin_bad | bit |  |
| 4.6 | bms_pin_bad | bit |  |
| 4.7 | bspd_pin_ok | bit |  |
| 5.0 | rearm_required | bit |  |
| 5.1 | torque_valid | bit |  |
| 5.2 | residual_fault | bit |  |
| 5.3 | discharge_limit_valid | bit |  |
| 5.4 | discharge_limit_old | bit |  |
| 5.5 | inverter_latched | bit |  |
| 5.6 | inverter_start_late | bit |  |
| 5.7 | torque_overrun | bit |  |
| 6 | apps1_percent | i8 | % |
| 7 | apps2_percent | i8 | % |

## 0x704 ecu_faults

From the ECU, every 20 ms. Each bit: the fault was there since the last message. What each does is in ecu_fault_table.h.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.0 | hard_fault | bit |  |
| 0.1 | imd | bit |  |
| 0.2 | bms | bit |  |
| 0.3 | bspd | bit |  |
| 0.4 | cm200_fault | bit |  |
| 0.5 | cm200_not_ready | bit |  |
| 0.6 | ams_health | bit |  |
| 0.7 | ams_no_torque | bit |  |
| 1.0 | can | bit |  |
| 1.1 | can_rx | bit |  |
| 1.2 | can_tx | bit |  |
| 1.3 | can_hardware | bit |  |
| 1.4 | pedal | bit |  |
| 1.5 | brake | bit |  |
| 1.6 | brake_and_pedal | bit |  |
| 1.7 | pack_current | bit |  |
| 2.0 | coolant | bit |  |
| 2.1 | torque_late | bit |  |
| 2.2 | task_stuck | bit |  |
| 2.3 | startup | bit |  |
| 2.4 | can_not_started | bit |  |
| 2.5 | cm200_fault_pin | bit |  |
| 2.6 | cli | bit |  |
| 2.7 | accelerometer | bit |  |
| 3.0 | dashboard | bit |  |
| 4 | side_tasks_stopped | u8 | one bit each: CLI, accelerometer, dashboard, logger |
| 5 | brake1_percent | i8 | % |
| 6 | brake2_percent | i8 | % |
| 7 | rolling_counter | u8 |  |

## 0x705 ecu_limiter

From the ECU, every 20 ms. The measured-current limiter.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | torque_limit | i16 | 0.1 Nm |
| 2 | current_target | u16 | 0.1 A |
| 4 | gain | u16 | 0.001 |
| 6 | over_limit | u8 | 2 ms |
| 7.0 | fault_reason | u4 |  |
| 7.4 | fault | bit |  |
| 7.5 | data_lost | bit |  |
| 7.6 | fast_current | bit |  |

## 0x706 ecu_acceleration

From the ECU, every 200 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | x | i16 | 0.001 g |
| 2 | y | i16 | 0.001 g |
| 4 | z | i16 | 0.001 g |
| 6 | temperature | i16 | 0.1 C |

## 0x707 ecu_rotation

From the ECU, every 200 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | x | i16 | 0.1 deg/s |
| 2 | y | i16 | 0.1 deg/s |
| 4 | z | i16 | 0.1 deg/s |
| 6 | bus_freed | u16 | times the sensor bus had to be freed |

## 0x708 ecu_coolant

From the ECU, every 200 ms. -32768: not known.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | pressure | i16 | 0.01 psi |
| 2 | flow | i16 | 0.01 l/min |
| 4 | temp_in | i16 | 0.1 C |
| 6 | temp_out | i16 | 0.1 C |

## 0x709 ecu_pump

From the ECU, every 200 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | command | u16 | 0.1 % |
| 2 | s_duty | u8 | % |
| 3 | gate_duty | u8 | % |
| 4 | fault_flags | u16 |  |
| 6 | pump_flags | u8 |  |
| 7.0 | mode | u4 | 0 automatic, 1 full speed after a fault, 2 by hand |
| 7.4 | sensors_valid | bit |  |

## 0x70A ecu_timing

From the ECU, every 100 ms. 65535: that or longer.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | torque_last | u16 | us |
| 2 | torque_longest | u16 | us |
| 4 | last_check_last | u16 | us |
| 6 | last_check_longest | u16 | us |

## 0x70B ecu_ages

From the ECU, every 100 ms. 65535: that or longer, or never.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | ams_limit | u16 | ms |
| 2 | ams_status | u16 | ms |
| 4 | inverter_state | u16 | ms |
| 6 | inverter_torque | u16 | ms |

## 0x70C ecu_inverter_check

From the ECU, every 100 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | echo_mismatches | u16 |  |
| 2 | restarts | u16 |  |
| 4 | voltage_difference | i16 | 0.1 V, inverter minus AMS |
| 6.0 | voltage_compared | bit |  |
| 6.1 | voltage_mismatch | bit |  |
| 6.2 | echo_warning | bit |  |
| 6.3 | counter_warning | bit |  |
| 6.4 | timer_warning | bit |  |
| 6.5 | echo_fault | bit |  |
| 6.6 | counter_fault | bit |  |
| 6.7 | timer_reset_fault | bit |  |
| 7 | frames_bad | u8 | wraps |

## 0x70D ecu_current_model

From the ECU, every 100 ms. 0 in builds that measure the current instead.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | lowest | i16 | 0.1 A |
| 2 | highest | i16 | 0.1 A |
| 4 | violations | u16 |  |
| 6 | steady_steps | u8 |  |
| 7 | change_steps | u8 |  |

## 0x70E ecu_event

From the ECU. When it happens. A row of the ECU's event file.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | number | u8 | ecu_event_id_t |
| 1 | edge | u8 | ecu_event_edge_t |
| 2 | duration | u16 | ms, 65535: that or longer |
| 4 | value | i32 |  |

## 0x70F ecu_register

From the ECU. When a setup register of the chip changed.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | number | u8 |  |
| 4 | value | u32 |  |

## 0x710 ecu_can_received

From the ECU, every 1000 ms. Wrap.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | used | u32 |  |
| 4 | ignored | u32 |  |

## 0x711 ecu_can_receive_errors

From the ECU, every 1000 ms. Wrap.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | malformed | u16 |  |
| 2 | remote | u16 |  |
| 4 | overruns | u16 |  |
| 6 | overruns_detail | u16 |  |

## 0x712 ecu_can_torque

From the ECU, every 1000 ms. Torque messages. Wrap.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | sent | u16 |  |
| 2 | lost | u16 |  |
| 4 | resent | u16 |  |
| 6 | rejected | u16 |  |

## 0x713 ecu_can_wait

From the ECU, every 1000 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | wait_longest | u16 | us |
| 2 | wait_timeouts | u16 |  |
| 4 | complete_timeouts | u16 |  |
| 6 | last_rejection_reason | u8 |  |
| 7 | late_calculations | u8 | wraps |

## 0x714 ecu_can_other

From the ECU, every 1000 ms. Messages after the torque message. Wrap.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | sent | u32 | this logger data |
| 4 | lost | u16 |  |
| 6 | dropped | u16 |  |

## 0x715 ecu_can_health

From the ECU, every 1000 ms. Wrap.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | soft_errors | u16 |  |
| 2 | recoveries | u16 |  |
| 4 | restarts | u16 |  |
| 6 | receive_recoveries | u16 |  |

## 0x716 ecu_can_feedback

From the ECU, every 1000 ms. 0x6F0. Wrap.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | sent | u16 |  |
| 2 | lost | u16 |  |
| 4 | deferred | u16 |  |
| 6 | failed | u16 |  |

## 0x717 ecu_can_error

From the ECU, every 1000 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | last_error | u32 | HAL_CAN_ERROR bits |
| 4 | receive_interrupt_longest | u16 | us |
| 6 | receive_interrupt_full | u16 | wraps |

## 0x718 ecu_pedal_range

From the ECU, every 1000 ms. Lowest and highest counts since the start.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | apps1_low | u16 |  |
| 2 | apps1_high | u16 |  |
| 4 | apps2_low | u16 |  |
| 6 | apps2_high | u16 |  |

## 0x719 ecu_brake_range

From the ECU, every 1000 ms. Lowest and highest counts since the start.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | brake1_low | u16 |  |
| 2 | brake1_high | u16 |  |
| 4 | brake2_low | u16 |  |
| 6 | brake2_high | u16 |  |

## 0x71A ecu_supply

From the ECU, every 1000 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | supply | u16 | mV |
| 2 | chip_temp | i16 | 0.1 C |
| 4 | supply_dips | u16 |  |
| 6 | reset_cause | u8 | top byte of RCC_CSR |
| 7.0 | valid | bit |  |

## 0x71B ecu_limiter_counts

From the ECU, every 1000 ms. Wrap.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | backoffs | u16 |  |
| 2 | trips | u16 |  |
| 4 | data_lost | u16 |  |
| 6 | too_late | u16 |  |

## 0x71C ecu_logger

From the ECU, every 1000 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | rows | u32 |  |
| 4 | session | u16 |  |
| 6 | rate | u8 | Hz |
| 7.0 | active | bit |  |
| 7.1 | raw_on | bit |  |
| 7.2 | files_open | bit |  |
| 7.3 | card_ok | bit |  |

## 0x71D ecu_logger_raw

From the ECU, every 1000 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | records | u32 |  |
| 4 | dropped | u16 |  |
| 6 | most_waiting | u16 |  |

## 0x71E ecu_logger_card

From the ECU, every 1000 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | write_errors | u16 |  |
| 2 | card_retries | u16 |  |
| 4 | event_rows | u16 |  |
| 6 | last_error | u8 |  |
| 7 | auto_stops | u8 |  |

## 0x71F ecu_firmware

From the ECU, every 1000 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | commit | u32 | first 8 digits in hexadecimal |
| 4 | uptime | u32 | ms |
