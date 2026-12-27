# CAN messages between the AMS and the ECU, and from both for a logger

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
| 6 | temp_reason | u8 | temperature_fault_reason_t |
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

## 0x690 log_heartbeat

From the AMS, every 500 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | version | u8 | 4 |
| 1 | sequence | u8 | of the snapshot, as in 0x6AD |
| 2 | state | u8 | app_state_t |
| 3.0 | bms_ok | bit |  |
| 3.1 | air_state | bit |  |
| 3.2 | imd_ok | bit |  |
| 3.3 | hard_fault | bit |  |
| 3.4 | soft_fault | bit |  |
| 3.5 | charger_fault | bit |  |
| 3.6 | can_fault | bit |  |
| 3.7 | bms_inhibited | bit |  |
| 4.0 | voltage_valid | bit |  |
| 4.1 | current_valid | bit |  |
| 4.2 | temp_valid | bit |  |
| 4.3 | voltage_read_fault | bit |  |
| 4.4 | temp_read_fault | bit |  |
| 4.5 | sensor_fault | bit | current sensor |
| 4.6 | voltage_latched | bit |  |
| 4.7 | temp_latched | bit |  |
| 5.0 | current_fault | bit |  |
| 5.1 | current_sensor_fault | bit | the same as sensor_fault |
| 5.2 | current_warning | bit |  |
| 5.3 | current_pending | bit |  |
| 5.4 | current_confirmed | bit |  |
| 5.5 | current_latched | bit |  |
| 5.6 | fuse_fault | bit |  |
| 5.7 | estimator_fault | bit |  |
| 6 | uptime | u16 | s |

## 0x691 log_fault_reasons

From the AMS, every 500 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | voltage | u8 | voltage_fault_reason_t |
| 1 | voltage_latched | u8 | voltage_fault_reason_t |
| 2 | temp | u8 | temperature_fault_reason_t |
| 3 | temp_pending | u8 | temperature_fault_reason_t |
| 4 | temp_latched | u8 | temperature_fault_reason_t |
| 5 | current | u8 | current_fault_reason_t |
| 6 | current_latched | u8 | current_fault_reason_t |
| 7 | current_mode | u8 | current_fault_mode_t |

## 0x692 log_pack

From the AMS, every 500 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | pack_voltage | u16 | 0.1 V |
| 2 | pack_current | i16 | 0.1 A, discharge is positive |
| 4 | min_cell | u16 | mV |
| 6 | max_cell | u16 | mV |

## 0x693 log_temp

From the AMS, every 500 ms.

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

## 0x694 log_voltage_health

From the AMS, every 500 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | max_cell_segment | u8 |  |
| 1 | max_cell_index | u8 |  |
| 2 | min_cell_segment | u8 |  |
| 3 | min_cell_index | u8 |  |
| 4 | usable_cells | u8 |  |
| 5 | updated_cells | u8 |  |
| 6 | stale_cells | u8 |  |
| 7 | bad_checksum | u8 | cells |

## 0x695 log_temp_health

From the AMS, every 500 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | max_temp_segment | u8 |  |
| 1 | max_temp_index | u8 |  |
| 2 | min_temp_segment | u8 |  |
| 3 | min_temp_index | u8 |  |
| 4 | usable_temps | u8 |  |
| 5 | updated_temps | u8 |  |
| 6 | stale_temps | u8 |  |
| 7 | invalid_temps | u8 |  |

## 0x696 log_charger

From the AMS, every 500 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | target_voltage | u16 | 0.1 V |
| 2 | target_current | u16 | 0.1 A |
| 4 | voltage | u16 | 0.1 V |
| 6.0 | hardware_fail | bit |  |
| 6.1 | overtemp_fail | bit |  |
| 6.2 | input_voltage_fail | bit |  |
| 6.3 | voltage_sense_fail | bit |  |
| 6.4 | communication_fail | bit |  |
| 6.5 | temp_stop | bit |  |
| 6.6 | voltage_stop | bit |  |
| 6.7 | charge_disabled | bit |  |
| 7 | charger_flags | u8 | status byte of the charger |

## 0x697 log_current

From the AMS, every 500 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | pack_current | i16 | 0.1 A |
| 2 | range | u8 | current_sensor_range_t |
| 3 | reading | u8 | current_sensor_reason_t |
| 4 | fault | u8 | current_fault_reason_t |
| 5 | fault_latched | u8 | current_fault_reason_t |
| 6 | pending | u16 | ms |

## 0x698 log_cell_chips

From the AMS, every 500 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | status | u8 | HAL_StatusTypeDef |
| 1 | transfer | u8 | HAL_StatusTypeDef |
| 2 | last_op | u8 |  |
| 3 | errors | u8 |  |
| 4 | bad_checksum | u16 | one bit for each chip |
| 6 | wrong_counter | u16 | one bit for each chip |

## 0x699 log_cell_chip_counts

From the AMS, every 500 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | errors | u16 |  |
| 2 | counter_errors | u16 |  |
| 4 | good_checksum | u16 | one bit for each chip |
| 6 | last_command | u16 |  |

## 0x69A log_pack_monitor

From the AMS, every 500 ms. ADBMS2950.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | status | u8 | HAL_StatusTypeDef |
| 1 | transfer | u8 | HAL_StatusTypeDef |
| 2 | last_op | u8 |  |
| 3 | errors | u8 |  |
| 4 | bad_checksum | u16 | one bit for each chip |
| 6.0 | enabled | bit |  |
| 7 | chips | u8 |  |

## 0x69B log_tasks

From the AMS, every 500 ms. One bit for each AMS_HEARTBEAT_*.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | stopped | u16 |  |
| 2 | seen | u16 |  |
| 4 | stopped_safety | u16 | only those that count for BMS_OK |
| 6.0 | task_fault | bit |  |
| 6.1 | log_task_fault | bit |  |
| 7 | log_task_heartbeat | u8 |  |

## 0x69C log_can

From the AMS, every 500 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | error_code | u32 | HAL_CAN_ERROR_* bits |
| 4 | bus_offs | u8 |  |
| 5 | errors | u8 |  |
| 6 | recoveries | u8 |  |
| 7.0 | bus_off_fault | bit |  |
| 7.1 | recovering | bit |  |

## 0x69D log_safety

From the AMS, every 500 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | reset_flags | u32 | RCC_CSR |
| 4 | last_panic | u8 | ams_panic_reason_t |
| 5 | panics | u8 |  |
| 6 | blocked_bms_ok | u8 | how often BMS_OK was kept off |
| 7.0 | panic_active | bit |  |
| 7.1 | bms_inhibited | bit |  |
| 7.2 | balance_inhibited | bit |  |
| 7.3 | bms_ok | bit |  |
| 7.4 | hard_fault | bit |  |
| 7.5 | task_fault | bit |  |
| 7.6 | log_task_fault | bit |  |

## 0x69E log_watchdog

From the AMS, every 500 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.0 | enabled | bit |  |
| 0.1 | started | bit |  |
| 0.2 | feeding | bit |  |
| 1 | last_block | u8 | ams_watchdog_block_reason_t |
| 2 | feeds | u16 |  |
| 4 | blocks | u16 |  |
| 6 | since_last_feed | u16 | 0.1 s |

## 0x69F log_cell_chip_checks

From the AMS, every 500 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | scans | u16 |  |
| 2 | status_checks | u8 |  |
| 3 | config_checks | u8 |  |
| 4 | open_wire_checks | u8 |  |
| 5 | last_status | u8 | HAL_StatusTypeDef |
| 6.0 | fault | bit |  |
| 6.1 | config_fault | bit |  |
| 6.2 | status_fault | bit |  |
| 6.3 | open_wire_fault | bit |  |
| 6.4 | scan_active | bit |  |
| 6.5 | hil_build | bit |  |
| 6.6 | balance_write_fault | bit |  |
| 6.7 | voltage_degraded | bit |  |
| 7.0 | hil_measured | bit |  |
| 7.1 | hil_truth | bit |  |
| 7.2 | hil_summary | bit |  |
| 7.3 | temp_unavailable | bit |  |
| 7.4 | chips_ready | bit |  |
| 7.5 | last_scan_ok | bit |  |
| 7.6 | only_c_readings | bit | the same as voltage_degraded |
| 7.7 | s_reading_fault | bit |  |

## 0x6A0 log_cells

From the AMS, every 500 ms. Three cells, each group once every 500 ms, 0xFFFF or 0 when not valid.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.0 | segment | u3 | from 0 |
| 0.3 | sequence | u5 | low bits of the snapshot sequence in 0x6AD |
| 1 | first_cell | u8 | from 0 |
| 2 | cell_0 | u16 | mV |
| 4 | cell_1 | u16 | mV |
| 6 | cell_2 | u16 | mV |

## 0x6A1 log_temps

From the AMS, every 500 ms. Three thermistors, each group once every 500 ms, -32768 when not valid.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.0 | segment | u3 | from 0 |
| 0.3 | sequence | u5 | as in 0x6A0 |
| 1 | first_sensor | u8 | from 0 |
| 2 | temp_0 | i16 | 0.1 C |
| 4 | temp_1 | i16 | 0.1 C |
| 6 | temp_2 | i16 | 0.1 C |

## 0x6A2 log_cell_masks

From the AMS, every 500 ms. One bit for each cell of a segment.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.0 | segment | u3 | from 0 |
| 0.3 | sequence | u5 | as in 0x6A0 |
| 1 | updated | u16 |  |
| 3 | usable | u16 |  |
| 5 | stale | u16 |  |

## 0x6A3 log_temp_masks

From the AMS, every 500 ms. One bit for each thermistor of a segment.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.0 | segment | u3 | from 0 |
| 0.3 | sequence | u5 | as in 0x6A0 |
| 1 | updated | u24 |  |
| 4 | usable | u24 |  |

## 0x6A4 log_temp_bad_masks

From the AMS, every 500 ms. One bit for each thermistor of a segment.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.0 | segment | u3 | from 0 |
| 0.3 | sequence | u5 | as in 0x6A0 |
| 1 | stale | u24 |  |
| 4 | invalid | u24 |  |

## 0x6A5 log_cell_checksums

From the AMS, every 500 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.0 | segment | u3 | from 0 |
| 0.3 | sequence | u5 | as in 0x6A0 |
| 1 | bad_checksum | u16 | one bit for each cell |
| 3 | bad_cells | u8 |  |

## 0x6A6 log_current_adc

From the AMS, every 500 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | count_800a | u16 | converter counts |
| 2 | count_50a | u16 | converter counts |
| 4 | range | u8 | current_sensor_range_t |
| 5 | reading | u8 | current_sensor_reason_t |
| 6.0 | fresh_800a | bit |  |
| 6.1 | fresh_50a | bit |  |
| 6.2 | last_read_ok | bit |  |
| 6.3 | current_valid | bit |  |
| 6.4 | sensor_fault | bit |  |
| 6.5 | zero_calibrated | bit |  |
| 7 | zero_count | u8 |  |

## 0x6A7 log_charger_detail

From the AMS, every 500 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | current | i16 | 0.1 A |
| 2 | disable_reasons | u16 | bits |
| 4 | last_send | u8 | HAL_StatusTypeDef |
| 5 | sent | u8 |  |
| 6 | received | u8 |  |
| 7 | send_errors | u8 |  |

## 0x6A8 log_temp_checks

From the AMS, every 500 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | filtered_max | i16 | 0.1 C |
| 2 | max_rate | i16 | 0.1 C/s |
| 4.0 | open | bit |  |
| 4.1 | short | bit |  |
| 4.2 | jump | bit |  |
| 4.3 | fast_rise | bit |  |
| 4.4 | filter_valid | bit |  |
| 5 | fan_reason | u8 |  |
| 6 | fan_command | u8 | % |
| 7.0 | fan_on | bit |  |
| 7.1 | fan_driver_fault | bit |  |
| 7.2 | temp_invalid | bit |  |
| 7.3 | temp_fault | bit |  |
| 7.4 | fan_max | bit |  |

## 0x6A9 log_temp_open_short

From the AMS, every 500 ms. One bit for each thermistor of a segment.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.0 | segment | u3 | from 0 |
| 0.3 | sequence | u5 | as in 0x6A0 |
| 1 | open | u24 |  |
| 4 | short | u24 |  |
| 7.0 | open_count | u4 |  |
| 7.4 | short_count | u4 |  |

## 0x6AA log_temp_jump_rise

From the AMS, every 500 ms. One bit for each thermistor of a segment.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.0 | segment | u3 | from 0 |
| 0.3 | sequence | u5 | as in 0x6A0 |
| 1 | jump | u24 |  |
| 4 | fast_rise | u24 |  |
| 7.0 | jump_count | u4 |  |
| 7.4 | fast_rise_count | u4 |  |

## 0x6AB log_cell_jump_stuck

From the AMS, every 500 ms. One bit for each cell of a segment.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.0 | segment | u3 | from 0 |
| 0.3 | sequence | u5 | as in 0x6A0 |
| 1 | jump | u16 |  |
| 3 | stuck | u16 |  |
| 5 | jump_count | u8 |  |
| 6 | stuck_count | u8 |  |
| 7.0 | any_jump | bit |  |
| 7.1 | any_stuck | bit |  |

## 0x6AC log_rtos_memory

From the AMS, every 500 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | heap_free | u16 | 16 bytes |
| 2 | heap_least | u16 | 16 bytes |
| 4 | stack_low | u16 | one bit for each task |
| 6 | stack_least | u8 | words |
| 7.0 | fault | bit |  |
| 7.1 | stack_warning | bit |  |
| 7.2 | heap_warning | bit |  |
| 7.3 | stack_overflow | bit |  |
| 7.4 | out_of_heap | bit |  |
| 7.5 | assert_failed | bit |  |
| 7.6 | stack_critical | bit |  |

## 0x6AD log_snapshot

From the AMS, every 500 ms. Comes before the frames of each segment.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | version | u8 | 2 |
| 1 | sequence | u8 |  |
| 2 | part | u8 | segment from 0, part 0 also has 0x690 to 0x69F |
| 3 | parts | u8 |  |
| 4 | measurement_sequence | u32 |  |

## 0x6AE log_pack_monitor_sample

From the AMS, every 500 ms. ADBMS2950, only a build with it. -32768 or 65535 when not valid.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | current_1 | i16 | 0.01 A |
| 2 | current_2 | i16 | 0.01 A |
| 4 | voltage_1 | u16 | 0.1 V |
| 6 | voltage_2 | u16 | 0.1 V |

## 0x6AF log_pack_monitor_health

From the AMS, every 500 ms. ADBMS2950, only a build with it.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.0 | initialized | bit |  |
| 0.1 | id_valid | bit |  |
| 0.2 | config_valid | bit |  |
| 0.3 | sample_valid | bit |  |
| 0.4 | current_valid | bit |  |
| 0.5 | voltage_valid | bit |  |
| 0.6 | reference_up | bit |  |
| 0.7 | snapshot | bit |  |
| 1 | stage | u8 |  |
| 2 | reason | u8 |  |
| 3 | device | u8 |  |
| 4 | conversions | u16 |  |
| 6 | age | u16 | ms |

## 0x6B0 log_pack_monitor_raw

From the AMS, every 500 ms. ADBMS2950, only a build with it.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | current_1 | i32 | converter counts |
| 4 | voltage_1 | i16 | converter counts |
| 6 | phase | u8 |  |
| 7 | calibration | u8 |  |

## 0x6B1 log_old_pages

From the AMS. The telemetry of 2025, only with AMS_ENABLE_LEGACY_CAN_TELEMETRY, never in the car.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | number | u16 | what the three words are, see app/can/can_ecu_frames.c |
| 2 | word_0 | u16 |  |
| 4 | word_1 | u16 |  |
| 6 | word_2 | u16 |  |

## 0x6B2 log_estimator

From the AMS, every 500 ms. The segment that sets the limit.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | segment | u8 | from 0 |
| 1.0 | valid | bit |  |
| 1.1 | hil_source | bit |  |
| 1.2 | fault | bit |  |
| 1.3 | stale | bit |  |
| 1.4 | clamped | bit |  |
| 1.5 | only_counting | bit | charge from current only |
| 1.6 | model_clamped | bit |  |
| 1.7 | soh_advisory | bit |  |
| 2 | charge | u16 | 0.01 % |
| 4 | innovation | i16 | mV |
| 6 | r0 | u16 | 0.01 mOhm |

## 0x6B3 log_can_send

From the AMS, every 500 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | late_protected | u16 |  |
| 2 | replaced_detail | u16 |  |
| 4 | dropped_detail | u16 | after a bus-off |
| 6 | replaced_protected | u8 |  |
| 7.0 | suspended | bit |  |
| 7.1 | latched_inhibit | bit |  |
| 7.2 | bus_off | bit |  |
| 7.3 | recovering | bit |  |
| 7.4 | detail_overflow | bit |  |
| 7.5 | commit_rejected | bit |  |

## 0x6B4 log_estimator_voltage

From the AMS, every 500 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | segment | u8 | from 0 |
| 1.0 | raw_valid | bit |  |
| 1.1 | avg8_valid | bit |  |
| 1.2 | iir_valid | bit |  |
| 1.4 | source | u2 | AMS_ESTIMATOR_VOLTAGE_SOURCE |
| 2 | avg8_minus_raw | i16 | mV |
| 4 | iir_minus_raw | i16 | mV |
| 6 | sequence | u16 | of the measurement |

## 0x6B5 log_ekf_state

From the AMS, every 100 ms. 0x6B5 to 0x6C0 only with AMS_ENABLE_TUNING_CAN.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | segment | u8 | from 0 |
| 1 | sequence | u8 |  |
| 2 | charge | u16 | 0.01 % |
| 4 | vp1 | i16 | mV |
| 6 | vp2 | i16 | mV |

## 0x6B6 log_ekf_model

From the AMS, every 100 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | segment | u8 | from 0 |
| 1 | sequence | u8 |  |
| 2 | measured | u16 | mV, segment voltage |
| 4 | predicted | u16 | mV |
| 6 | innovation | i16 | mV |

## 0x6B7 log_ekf_covariance

From the AMS, every 500 ms.

| Page | At | Field | Type | Unit and meaning |
|---|---|---|---|---|
|  | 0 | segment | u8 | from 0 |
|  | 1.0 | sequence | u6 |  |
|  | 1.6 | page | u2 |  |
| 0 | 2 | p_soc | u16 | 1e-09 |
| 0 | 4 | p_vp1 | u16 | 1e-09 V2 |
| 0 | 6 | p_vp2 | u16 | 1e-09 V2 |
| 1 | 2 | p_r0 | u16 | 1e-12 Ohm2 |
| 1 | 4 | measurement_noise | u16 | 1e-09 V2 |
| 1 | 6 | dt_clamps | u16 |  |
| 2 | 2 | innovation_rejects | u16 |  |
| 2 | 4 | fault_flags | u16 | AMS_EKF_FAULT_* bits |
| 2 | 6 | innovation_sigma | u16 | mV |
| 3 | 2 | p_soc_vp1 | i16 | 1e-07 V |
| 3 | 4 | p_soc_vp2 | i16 | 1e-07 V |
| 3 | 6 | p_vp1_vp2 | i16 | 1e-07 V2 |

## 0x6B8 log_ekf_soh

From the AMS, every 500 ms.

| Page | At | Field | Type | Unit and meaning |
|---|---|---|---|---|
|  | 0 | segment | u8 | from 0 |
|  | 1.0 | sequence | u7 |  |
|  | 1.7 | page | bit |  |
| 0 | 2 | r0 | u16 | uOhm |
| 0 | 4 | growth | u16 | 0.0001 |
| 0 | 6 | confidence | u8 | % |
| 0 | 7.0 | valid | bit |  |
| 0 | 7.1 | status | u4 |  |
| 0 | 7.5 | update_rejected | bit |  |
| 1 | 2 | reference_r0 | u16 | uOhm |
| 1 | 4 | r0_variance | u16 | 1e-12 Ohm2 |
| 1 | 6 | reject_flags | u16 |  |

## 0x6B9 log_ekf_inputs

From the AMS, every 500 ms.

| Page | At | Field | Type | Unit and meaning |
|---|---|---|---|---|
|  | 0 | segment | u8 | from 0 |
|  | 1.0 | sequence | u6 |  |
|  | 1.6 | page | u2 |  |
| 0 | 2 | voltage_raw | u16 | mV |
| 0 | 4 | voltage_avg8 | u16 | mV |
| 0 | 6 | voltage_iir | u16 | mV |
| 1 | 2 | pack_current | i16 | 0.1 A |
| 1 | 4 | surface_temp | i16 | 0.1 C |
| 1 | 6 | core_temp | i16 | 0.1 C |
| 2 | 2 | measurement_sequence | u16 |  |
| 2 | 4 | current_sequence | u16 |  |
| 2 | 6 | measurement_age | u8 | 10 ms |
| 2 | 7 | current_age | u8 | 10 ms |
| 3 | 2 | fresh_temps | u8 |  |
| 3 | 3 | model_domain | u8 | AMS_EKF_MODEL_DOMAIN_* bits |
| 3 | 4 | covariance_repairs | u16 |  |
| 3 | 6 | soh_accepted | u8 |  |
| 3 | 7 | soh_rejected | u8 |  |

## 0x6BA log_limit_discharge

From the AMS, every 200 ms. 0x6BA to 0x6BC, 0x6BE and 0x6C0: horizon 0 to 3 is 0.1, 1, 10 and 30 s.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | horizon | u8 |  |
| 1 | sequence | u8 |  |
| 2 | model | i16 | 0.1 A |
| 4 | after_strategy | i16 | 0.1 A |
| 6 | final | i16 | 0.1 A |

## 0x6BB log_limit_charge

From the AMS, every 200 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | horizon | u8 |  |
| 1 | sequence | u8 |  |
| 2 | model | i16 | 0.1 A |
| 4 | after_strategy | i16 | 0.1 A |
| 6 | final | i16 | 0.1 A |

## 0x6BC log_limit_binding

From the AMS, every 200 ms.

| Page | At | Field | Type | Unit and meaning |
|---|---|---|---|---|
|  | 0.0 | horizon | u4 |  |
|  | 0.4 | page | u4 |  |
|  | 1 | sequence | u8 |  |
| 0 | 2 | discharge_binding | u8 | ams_sop_binding_t: what limits |
| 0 | 3 | discharge_segment | u8 |  |
| 0 | 4 | discharge_cell | u8 |  |
| 0 | 5 | charge_binding | u8 | ams_sop_binding_t |
| 0 | 6 | charge_segment | u8 |  |
| 0 | 7 | charge_cell | u8 |  |
| 1 | 2 | discharge_min_cell | u16 | mV |
| 1 | 4 | charge_max_cell | u16 | mV |
| 1 | 6 | discharge_power | i16 | 0.1 kW |

## 0x6BD log_fuse

From the AMS, every 200 ms.

| Page | At | Field | Type | Unit and meaning |
|---|---|---|---|---|
|  | 0 | page | u8 |  |
| 0 | 1.0 | valid | bit |  |
| 0 | 1.1 | authority_valid | bit |  |
| 0 | 1.2 | budget_used | bit |  |
| 0 | 2 | utilization | u16 | 0.0001 |
| 0 | 4 | temperature | i16 | 0.1 C |
| 0 | 6 | derating | u16 | 0.0001 |
| 1 | 1 | reasons_low | u8 |  |
| 1 | 2 | effective_current | i16 | 0.1 A |
| 1 | 4 | equivalent_current | i16 | 0.1 A, at 25 C |
| 1, 2 | 6 | melt_time | u16 | 0.1 s |
| 2 | 1 | sequence | u8 |  |
| 2 | 2 | reasons | u16 |  |
| 2 | 4 | typical_melt_time | u16 | 0.1 s |

## 0x6BE log_fuse_limit

From the AMS, every 200 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | horizon | u8 |  |
| 1.0 | valid | bit |  |
| 1.1 | authority_valid | bit |  |
| 1.2 | budget_used | bit |  |
| 2 | fuse_limit | u16 | 0.1 A |
| 4 | hardware_limit | u16 | 0.1 A |
| 6 | limit_reasons | u16 | low bits of AMS_SOP_REASON_* |

## 0x6BF log_tuning

From the AMS, every 100 ms. Pages 128 to 131: first charge estimate of segment 1 to 4, every 1000 ms.

| Page | At | Field | Type | Unit and meaning |
|---|---|---|---|---|
|  | 0 | page | u8 |  |
|  | 1 | sequence | u8 |  |
| 0 | 2 | segments | u8 |  |
| 0 | 3.0 | limit_valid | bit |  |
| 0 | 3.1 | limit_authority | bit |  |
| 0 | 4 | estimator_step | u32 |  |
| 1 | 2 | source_time | u32 | ms |
| 1 | 6 | measurement_sequence | u16 |  |
| 128 to 131 | 2 | start_state | u8 |  |
| 128 to 131 | 3 | start_reason | u8 |  |
| 128 to 131 | 4 | start_samples | u8 |  |
| 128 to 131 | 5 | start_rejects | u8 |  |
| 128 to 131 | 6 | start_charge | u16 | 0.01 % |

## 0x6C0 log_limit_reasons

From the AMS, every 200 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | horizon | u8 |  |
| 1 | sequence | u8 |  |
| 2 | charge_power | i16 | 0.1 kW |
| 4 | reasons | u32 | AMS_SOP_REASON_* bits |

## 0x6C1 log_cell_info

From the AMS, every 1000 ms. 0xFF where a value is not valid.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.0 | resets_valid | bit | for the two counts |
| 0.1 | parallel_checked | bit |  |
| 0.2 | parallel_warning | bit |  |
| 0.3 | weakest_valid | bit |  |
| 0.4 | weakest_held | bit |  |
| 1 | sequence | u8 |  |
| 2 | chip_resets | u8 |  |
| 3 | chain_restarts | u8 |  |
| 4 | weakest_charge | u16 | 0.1 % |
| 6.0 | weakest_cell | u4 | from 0 |
| 6.4 | weakest_segment | u4 | from 0 |
| 7.0 | suspect_cell | u4 | from 0 |
| 7.4 | suspect_segment | u4 | from 0 |

## 0x6C2 log_chip_reset

From the AMS, every 1000 ms. The last cell chip that reset by itself. Also at once after an event.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | sequence | u8 |  |
| 1 | chips | u8 | one bit for each segment, 0 is none since the start |
| 2.0 | full_restart | bit |  |
| 2.1 | bms_ok_dropped | bit |  |
| 2.2 | finished | bit |  |
| 3 | duration | u16 | ms, 65535 while it runs |
| 5 | quiet_recoveries | u8 |  |
| 6 | full_restarts | u8 |  |

## 0x6C3 log_blockers

From the AMS, every 1000 ms. What blocks BMS_OK and lowers the limit. Also when it changes, at most every 100 ms.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.0 | bms_ok | bit |  |
| 0.1 | limit_held | bit |  |
| 0.2 | backup_limit | bit |  |
| 0.3 | test_relaxed | bit |  |
| 0.4 | sequence | u4 |  |
| 1 | blockers | u24 | AMS_BMS_BLOCK_* bits |
| 4 | limit_reason | u8 | 0 not lowered, 1 BMS_OK is off, 0x40 + ams_sop_binding_t, 0x80 + bit of AMS_SOP_REASON_* |
| 5.0 | segment | u4 | from 0 |
| 5.4 | place | u4 | 0 none, 1 cell, 2 thermistor, 3 chip |
| 6 | index | u8 | cell or thermistor from 0 |
| 7 | detail | u8 | reason of the first of voltage, temperature, current that blocks |

## 0x6C4 log_noise

From the AMS, every 1000 ms. Counts since the last frame.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.0 | bus_offs | u4 |  |
| 0.4 | sequence | u4 |  |
| 1 | bad_replies_1 | u8 | cell chip of segment 1 |
| 2 | bad_replies_2 | u8 |  |
| 3 | bad_replies_3 | u8 |  |
| 4 | bad_replies_4 | u8 |  |
| 5 | spi_errors | u8 |  |
| 6 | bad_current | u8 |  |
| 7.0 | changed_register | u5 | 0 none, else place in ams_reg_table.c from 1 |
| 7.5 | brownout_level | u3 | 0 not known, 1 off, 2 to 4 level 1 to 3 |

## 0x6C5 log_crash

From the AMS. The last crash, three times after each start.

| Page | At | Field | Type | Unit and meaning |
|---|---|---|---|---|
|  | 0.0 | part | u4 |  |
|  | 0.4 | copy | u4 |  |
|  | 1 | number_low | u8 | record number |
| 0 | 2 | kind | u8 | 1 panic, 2 watchdog |
| 0 | 3 | reason | u8 | ams_panic_reason_t or ams_watchdog_block_reason_t |
| 0 | 4 | run | u32 | number of the run that crashed |
| 1 | 2 | stuck_tasks | u16 | AMS_HEARTBEAT_* bits |
| 1 | 4 | pc | u32 |  |
| 2 | 2 | reset_cause | u16 | top byte of RCC_CSR |
| 2 | 4 | lr | u32 |  |
| 3 | 2 | number_high | u16 | record number, bits 8 to 23 |
| 3 | 4 | cfsr | u32 |  |
| 4 | 2 | board | u16 | 1 AMS, 2 ECU |
| 4 | 4 | firmware | u32 | CRC of the firmware that crashed |
| 5 | 4 | uptime | u32 | ms |
| 6 | 4 | detail | u32 | assert line, task or fault address |
| 7 to 13 | 2 | call_newer | u24 | return address, bit 23: code in the RAM at 0 |
| 7 to 13 | 5 | call_older | u24 |  |

## 0x6C6 log_supply

From the AMS, every 200 ms. Pages 0 to 3: cell chip of segment 1 to 4, page 4: processor.

| Page | At | Field | Type | Unit and meaning |
|---|---|---|---|---|
|  | 0.0 | page | u4 |  |
|  | 0.4 | sequence | u4 |  |
|  | 1.0 | valid | bit |  |
| 4 | 1.1 | from_start | bit | supply and temp were only measured at the start |
| 4 | 1.4 | reset_reason | u3 | chip_reset_t |
|  | 2 | supply | u16 | mV, analog supply of the cell chip, 3.3 V of the processor |
|  | 4 | temp | i16 | 0.1 C |
| 0 to 3 | 6 | digital_supply | u16 | mV |
| 4 | 6 | dips | u16 | below about 2.9 V since the start |

## 0x6C7 log_noise_spectrum

From the AMS, every 250 ms. Only with AMS_CURRENT_STREAM. Parts 0 to 2: the largest peaks from 100 Hz to 50 kHz, part 3: bands.

| Page | At | Field | Type | Unit and meaning |
|---|---|---|---|---|
|  | 0.0 | part | u2 |  |
|  | 0.4 | sequence | u4 |  |
| 0 to 2 | 1 | frequency | u16 | Hz, 0 is no further peak |
| 0 to 2 | 3 | level_50a | u16 | 0.1 mV |
| 0 to 2 | 5 | level_800a | u16 | 0.1 mV |
| 0 to 2 | 7.0 | verdict | u2 | 0 unknown, 1 real current, 2 pickup |
| 0 to 2 | 7.4 | out_of_range_50a | bit |  |
| 0 to 2 | 7.5 | out_of_range_800a | bit |  |
| 3 | 1 | to_1khz_50a | u8 | 0.01 mV x 10^((value - 1) / 40), 0 is less, also the next five |
| 3 | 2 | to_10khz_50a | u8 |  |
| 3 | 3 | to_50khz_50a | u8 |  |
| 3 | 4 | to_1khz_800a | u8 |  |
| 3 | 5 | to_10khz_800a | u8 |  |
| 3 | 6 | to_50khz_800a | u8 |  |
| 3 | 7 | stream_starts | u8 |  |

## 0x6C8 log_task

From the AMS, every 100 ms. One task each time.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | task | u8 | 0 error, 1 current, 2 cell chips, 3 CAN, 4 estimator, 5 fan, 6 IMD, 7 AIR, 8 command line, 9 idle, 10 interrupts |
| 1.0 | not_a_number | bit |  |
| 1.1 | divided_by_0 | bit |  |
| 1.2 | too_large | bit |  |
| 2 | processor_time | u16 | 0.1 % |
| 4 | longest | u16 | 0.01 ms |
| 6 | stack_free | u16 | words |

## 0x6C9 log_can_errors

From the AMS, every 1000 ms. Since the last frame.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | sequence | u8 |  |
| 1 | stuff | u8 |  |
| 2 | form | u8 |  |
| 3 | acknowledge | u8 |  |
| 4 | bit | u8 |  |
| 5 | crc | u8 |  |
| 6 | transmit_count | u8 | error counter of the chip |
| 7 | receive_count | u8 | error counter of the chip |

## 0x6CA log_waits

From the AMS, every 100 ms. A page each time. Counts from the start.

| Page | At | Field | Type | Unit and meaning |
|---|---|---|---|---|
|  | 0 | about | u8 | 0 task, 1 interrupts, 2 mutex, 3 queue, 4 critical sections |
|  | 1 | number | u8 | task as in 0x6C8, mutex or queue |
| 0 | 2 | late | u16 |  |
| 0 | 4 | skipped | u16 | periods |
| 0 | 6 | longest_cycle | u16 | 0.01 ms |
| 1 | 2 | processor_time | u16 | 0.1 % |
| 1 | 4 | longest | u16 | 0.01 ms |
| 1 | 6 | per_second | u16 |  |
| 2 | 2 | longest_wait | u16 | 0.01 ms |
| 2 | 4 | waited | u8 | task, 255 is none |
| 2 | 5 | held | u8 | task, 255 is none |
| 2 | 6 | waits | u8 |  |
| 2 | 7 | time_outs | u8 |  |
| 3 | 2 | most_used | u16 |  |
| 3 | 4 | size | u16 |  |
| 3 | 6 | lost | u16 |  |
| 4 | 2 | longest_off | u16 | us |
| 4 | 4 | code | u32 | address of the code that started it |

## 0x6CB log_fault_snapshot

From the AMS, every 20 ms. Only with AMS_CURRENT_STREAM, for 40 s after a fault: the pack current around it.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | frame | u8 | 0: a header, else 7 bytes of readings follow. AMS_ECU_CAN_CONTRACT.md has them |

## 0x6CC log_race_energy

From the AMS, every 500 ms. Only with AMS_RACE_ENERGY, for Tools/race_budget. Energy since the start of the AMS, at the pack.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.0 | state | u4 | 0 waiting, 1 counting, 2 stale, 3 broken until the next start |
| 0.4 | sequence | u4 | the 0x6CD with the same one is from the same moment |
| 1 | running | u16 | s, since the first complete reading. A jump is a restart |
| 3 | discharged | u24 | 0.01 Wh |
| 6 | returned | u16 | 0.1 Wh |

## 0x6CD log_race_charge

From the AMS, every 500 ms. Only with AMS_RACE_ENERGY, the charge to 0x6CC.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0.0 | reason | u4 | of broken: 1 BMS_OK was high too early, 2 no good reading for 10 s, 3 other calibration, 4 bad count |
| 0.4 | sequence | u4 |  |
| 1 | estimated | u8 | s, time with missing readings, counted too high on purpose |
| 2 | calibration | u8 | low byte of AMS_DHAB_CAL_ID |
| 3 | discharged | u24 | 0.0001 Ah |
| 6 | returned | u16 | 0.001 Ah |

## 0x6F0 ecu_feedback

From the ECU. What the ECU received from the AMS.

| At | Field | Type | Unit and meaning |
|---|---|---|---|
| 0 | version | u8 | 1 |
| 1 | last_sequence | u8 | of 0x680 |
| 2 | last_snapshot | u8 | of 0x6AD |
| 3.0 | ams_fresh | bit |  |
| 3.1 | authority_valid | bit |  |
| 3.2 | snapshot_complete | bit |  |
| 3.3 | raw_log_overflow | bit |  |
| 3.4 | logger_crashed | bit |  |
| 3.5 | side_task_stopped | bit |  |
| 4 | receive_drops | u16 |  |
| 6 | uptime | u16 |  |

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
