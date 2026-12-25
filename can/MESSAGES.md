# CAN messages between the AMS and the ECU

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
