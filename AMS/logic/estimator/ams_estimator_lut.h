/*
 * ams_estimator_lut.h
 * Author: Mahad Faisal* (2026)
 *
 * P42A ECM lookup tables used by the AMS physics-only DAEKF estimator.
 * 25 and 40 C are copied from the validated 75s6p P42A HIL plant / RA estimator
 * source. The rest is estimated from Molicel's pulse-power and discharge
 * curves and is not measured on our pack. All values are per representative
 * cell unless otherwise noted.
 */

#ifndef INC_ESTIMATOR_AMS_ESTIMATOR_LUT_H_
#define INC_ESTIMATOR_AMS_ESTIMATOR_LUT_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* First and last temperature of the tables. */
#define AMS_P42A_TEMP_MIN_C   (-10.0f)
#define AMS_P42A_TEMP_MAX_C   55.0f

float ams_p42a_ocv_v(float soc, float temp_c);
float ams_p42a_r0_ohm(float soc, float temp_c);
float ams_p42a_inv_c1(float soc, float temp_c);
float ams_p42a_neg_inv_tau1(float soc, float temp_c);
float ams_p42a_inv_r1_from_luts(float inv_c1, float neg_inv_tau1);

#ifdef __cplusplus
}
#endif

#endif /* INC_ESTIMATOR_AMS_ESTIMATOR_LUT_H_ */
