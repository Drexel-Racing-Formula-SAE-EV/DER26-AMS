/* Written by Tools/settings.py from config/settings.toml. Change it there.
 * Author: Mahad Faisal* (2026)
 * Included by ams_config.h, after the switches of the build. */
#ifndef AMS_SETTINGS_H
#define AMS_SETTINGS_H
#ifndef AMS_TEST_RELAXED
#error "Include the config header of the board instead"
#endif

/* cell_voltage */
#define CELL_OV_WARN_MV 4150u                                /* cell_voltage.high_warn: 4.15 V */
#define CELL_CHARGE_STOP_MV 4180u                            /* cell_voltage.charge_stop: 4.18 V */
#define CELL_OV_HARD_MV 4200u                                /* cell_voltage.high_trip: 4.2 V */
#define CELL_OV_SEVERE_MV 4250u                              /* cell_voltage.high_severe: 4.25 V */
#define CELL_OV_CONFIRM_SCANS 2u                             /* cell_voltage.high_trip_scans: 2 scans */
#define CELL_OV_CHARGE_CURRENT_A 5.0f                        /* cell_voltage.high_trip_charge: 5 A */
#define CELL_UV_WARN_MV 3000u                                /* cell_voltage.low_warn: 3.0 V */
#define CELL_UV_SOFT_MV 2800u                                /* cell_voltage.low_soft: 2.8 V */
#define CELL_UV_HARD_MV 2500u                                /* cell_voltage.low_trip: 2.5 V */
#define CELL_UV_SEVERE_MV 2300u                              /* cell_voltage.low_severe: 2.3 V */
#define CELL_UV_HARD_PERSIST_MS 500u                         /* cell_voltage.low_trip_time: 500 ms */
#define CELL_UV_RECOVER_MV 2550u                             /* cell_voltage.low_recover: 2.55 V */
#define CELL_UV_CONFIRM_SCANS 2u                             /* cell_voltage.low_trip_scans: 2 scans */
#define CELL_UV_LOAD_CURRENT_A 5.0f                          /* cell_voltage.low_trip_load: 5 A */

/* cell_temperature */
#define TEMP_HOT_WARNING_C 50.0f                             /* cell_temperature.warn: 50 C */
#define TEMP_HOT_HARD_C 60.0f                                /* cell_temperature.trip: 60 C */
#define TEMP_HOT_SEVERE_C 65.0f                              /* cell_temperature.severe: 65 C */
#define TEMP_HOT_HARD_CONFIRM_MS 1200u                       /* cell_temperature.trip_time: 1200 ms */
#define TEMP_HOT_SEVERE_CONFIRM_MS 1200u                     /* cell_temperature.severe_time: 1200 ms */
#define TEMP_CHARGE_MIN_C 0.0f                               /* cell_temperature.charge_min: 0 C */
#define TEMP_CHARGE_MAX_C 45.0f                              /* cell_temperature.charge_max: 45 C */

/* fans */
#define TEMP_FAN_RAMP_START_C 35.0f                          /* fans.start: 35 C */
#define TEMP_FAN_MAX_C 50.0f                                 /* fans.full: 50 C */
#define FAN_MIN_COMMAND_PERCENT 25.0f                        /* fans.lowest_speed: 25 % */
#define FAN_CHARGE_WARM_PERCENT 35.0f                        /* fans.charge_speed: 35 % */
#define FAN_OFF_HYSTERESIS_C 3.0f                            /* fans.off_below_start: 3 C */

/* discharge_current */
#define CURRENT_DISCHARGE_WARN_A 70.0f                       /* discharge_current.warn: 70 A */
#define CURRENT_DISCHARGE_TRIP_A 85.0f                       /* discharge_current.trip: 85 A */
#define CURRENT_DISCHARGE_TRIP_MS 500u                       /* discharge_current.trip_time: 500 ms */
#define CURRENT_DISCHARGE_FAST_TRIP_A 120.0f                 /* discharge_current.fast_trip: 120 A */
#define CURRENT_DISCHARGE_FAST_TRIP_MS 100u                  /* discharge_current.fast_trip_time: 100 ms */
#define CURRENT_DISCHARGE_EXTREME_A 240.0f                   /* discharge_current.extreme: 240 A */
#define CURRENT_EXTREME_TRIP_MS 40u                          /* discharge_current.extreme_time: 40 ms */

/* charge_current */
#define CURRENT_CHARGE_WARN_A 10.5f                          /* charge_current.warn: 10.5 A */
#define CURRENT_CHARGE_TRIP_A 12.0f                          /* charge_current.trip: 12 A */
#define CURRENT_CHARGE_TRIP_MS 500u                          /* charge_current.trip_time: 500 ms */
#define CURRENT_CHARGE_FAST_TRIP_A 15.0f                     /* charge_current.fast_trip: 15 A */
#define CURRENT_CHARGE_FAST_TRIP_MS 100u                     /* charge_current.fast_trip_time: 100 ms */
#define CURRENT_CHARGE_EXTREME_A 30.0f                       /* charge_current.extreme: 30 A */

/* regen_current */
#define CURRENT_REGEN_UNEXPECTED_A 5.0f                      /* regen_current.unexpected: 5 A */
#define CURRENT_REGEN_WARN_A 20.0f                           /* regen_current.warn: 20 A */
#define CURRENT_REGEN_TRIP_A 25.0f                           /* regen_current.trip: 25 A */
#define CURRENT_REGEN_TRIP_MS 500u                           /* regen_current.trip_time: 500 ms */
#define CURRENT_REGEN_FAST_TRIP_A 30.0f                      /* regen_current.fast_trip: 30 A */
#define CURRENT_REGEN_FAST_TRIP_MS 100u                      /* regen_current.fast_trip_time: 100 ms */
#define CURRENT_REGEN_EXTREME_A 50.0f                        /* regen_current.extreme: 50 A */

/* precharge_current */
#define CURRENT_PRECHARGE_WARN_A 0.8f                        /* precharge_current.warn: 0.8 A */
#define CURRENT_PRECHARGE_TRIP_A 1.2f                        /* precharge_current.trip: 1.2 A */
#define CURRENT_PRECHARGE_TRIP_MS 200u                       /* precharge_current.trip_time: 200 ms */
#define CURRENT_PRECHARGE_FAST_TRIP_A 2.0f                   /* precharge_current.fast_trip: 2 A */
#define CURRENT_PRECHARGE_FAST_TRIP_MS 40u                   /* precharge_current.fast_trip_time: 40 ms */

/* power_limit */
#define AMS_SOP_DISCHARGE_MAX_0S1_A 118.0f                   /* power_limit.max_0_1s: 118 A */
#define AMS_SOP_DISCHARGE_MAX_1S_A 80.0f                     /* power_limit.max_1s: 80 A */
#define AMS_SOP_DISCHARGE_MAX_10S_A 70.0f                    /* power_limit.max_10s: 70 A */
#define AMS_SOP_DISCHARGE_MAX_30S_A 70.0f                    /* power_limit.max_30s: 70 A */
#define AMS_FIRST_DRIVE_CAP_A 70.0f                          /* power_limit.first_drive_max: 70 A */
#define AMS_SOP_CHARGE_MAX_0S1_A 11.5f                       /* power_limit.charge_max_0_1s: 11.5 A */
#define AMS_SOP_CHARGE_MAX_A 10.0f                           /* power_limit.charge_max: 10 A */
#define AMS_SOP_CELL_LOW_V 2.8f                              /* power_limit.cell_low: 2.8 V */
#define AMS_SOP_CELL_HIGH_V 4.15f                            /* power_limit.cell_high: 4.15 V */
#define AMS_SOP_DISCHARGE_TEMP_MAX_C 55.0f                   /* power_limit.cell_temp_max: 55 C */
#define AMS_SOP_HOT_RAMP_C 5.0f                              /* power_limit.hot_ramp: 5 C */
#define AMS_SOP_CHARGE_TEMP_MAX_C 42.0f                      /* power_limit.charge_temp_max: 42 C */
#define AMS_SOP_CHARGE_TEMP_MIN_C 3.0f                       /* power_limit.charge_temp_min: 3 C */
#define AMS_SOP_SOC_MIN 0.05f                                /* power_limit.charge_left_min: 0.05 of full */
#define AMS_SOP_SOC_MAX 0.98f                                /* power_limit.charge_left_max: 0.98 of full */
#define AMS_SOP_DISCHARGE_RISE_A_PER_S 40.0f                 /* power_limit.rise_rate: 40 A/s */
#if AMS_TEST_RELAXED
#define AMS_POWER_LIMIT_HOLD_MS 1000u                        /* power_limit.keep_last: 250 ms, test 1000 ms */
#else
#define AMS_POWER_LIMIT_HOLD_MS 250u
#endif

/* power_backup */
#define AMS_POWER_BACKUP_A 35.0f                             /* power_backup.limit: 35 A */
#define AMS_POWER_BACKUP_MIN_CELL_MV 3300u                   /* power_backup.cell_min: 3.3 V */
#define AMS_POWER_BACKUP_MAX_DECI_C 450                      /* power_backup.temp_max: 45 C */
#define AMS_POWER_BACKUP_START_MS 30000u                     /* power_backup.start: 30000 ms */
#define AMS_POWER_BACKUP_RETRY_MS 1000u                      /* power_backup.retry: 1000 ms */

/* limp_mode */
#define AMS_LIMP_SOC 0.1f                                    /* limp_mode.charge_left: 0.1 of full */
#define AMS_LIMP_CURRENT_A 35.0f                             /* limp_mode.current: 35 A */

/* balancing */
#define BALANCE_START_MV 4100u                               /* balancing.start: 4.1 V */
#define BALANCE_ON_DELTA_MV 20u                              /* balancing.difference: 0.02 V */
#define BALANCE_MAX_CELLS_PER_SEG 4u                         /* balancing.cells_at_once: 4 per segment */

/* current_sensor */
#define CURRENT_50A_USE_LIMIT_A 45.0f                        /* current_sensor.small_range_until: 45 A */
#define CURRENT_800A_RETURN_TO_50A_LIMIT_A 38.0f             /* current_sensor.small_range_again: 38 A */
#define CURRENT_CHANNEL_AGREE_ABS_A 7.5f                     /* current_sensor.channels_agree: 7.5 A */
#define AMS_CURRENT_INVALID_GRACE_MS 400u                    /* current_sensor.bad_reading_time: 400 ms */

/* cell_reading */
#define VOLTAGE_READ_FAULT_CONFIRM_SCANS 4u                  /* cell_reading.lost_scans: 4 scans */
#define AMS_ADBMS_DIAG_CONFIRM_FAILS 5u                      /* cell_reading.failed_checks: 5 checks */
#define AMS_ADBMS_RESTART_AFTER_MS 1000u                     /* cell_reading.chip_restart: 1000 ms */
#define AMS_CHIP_RECOVERY_MAX_MS 400u                        /* cell_reading.chip_recovery: 400 ms */

/* charge_estimate */
#if !(AMS_WHEELS_UP_60S || AMS_DRIVE_60S)
#define AMS_EKF_ACQ_CURRENT_ENTER_A 0.5f                     /* charge_estimate.start_below: 2.5 A, bench 0.5 A */
#else
#define AMS_EKF_ACQ_CURRENT_ENTER_A 2.5f
#endif
#if !(AMS_WHEELS_UP_60S || AMS_DRIVE_60S)
#define AMS_EKF_ACQ_CURRENT_ABORT_A 1.0f                     /* charge_estimate.stop_above: 3.5 A, bench 1.0 A */
#else
#define AMS_EKF_ACQ_CURRENT_ABORT_A 3.5f
#endif

#endif
