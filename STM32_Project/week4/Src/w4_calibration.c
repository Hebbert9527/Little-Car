/* Geometry and measured x4 encoder ratios (rear-forward chassis). */
#include "w4_nav.h"

#ifndef W4_CAL_DIAMETER_R_M
#define W4_CAL_DIAMETER_R_M   0.068f    /* 68 mm tire OD */
#endif
#ifndef W4_CAL_CPR_R
#define W4_CAL_CPR_R          1561.60f  /* 15616 x4 counts / 10 turns */
#endif
#ifndef W4_CAL_CPR_L
#define W4_CAL_CPR_L          1559.45f  /* 31189 x4 counts / 20 turns */
#endif
#ifndef W4_CAL_ENC_SIGN_L
#define W4_CAL_ENC_SIGN_L     1
#endif
#ifndef W4_CAL_ENC_SIGN_R
#define W4_CAL_ENC_SIGN_R     1
#endif
#ifndef W4_CAL_TRACK_M
#define W4_CAL_TRACK_M        0.175f    /* 200 mm outer span - 2 * 12.5 mm */
#endif
#ifndef W4_CAL_IMU_SIGN
#define W4_CAL_IMU_SIGN       1
#endif
#ifndef W4_CAL_IMU_OFFSET_RAD
#define W4_CAL_IMU_OFFSET_RAD (W4_PI / 2)
#endif

void W4Calibration_Apply(void)
{
    w4_config.diameter_r_m   = W4_CAL_DIAMETER_R_M;
    w4_config.diameter_l_m   = W4_CAL_DIAMETER_R_M;
    w4_config.track_m        = W4_CAL_TRACK_M;
    /* Rear-forward chassis: logical left/right swap physical encoders & reverse sign. */
    w4_config.cpr_r          = W4_CAL_CPR_L;
    w4_config.cpr_l          = W4_CAL_CPR_R;
    w4_config.encoder_sign_r = -W4_CAL_ENC_SIGN_L;
    w4_config.encoder_sign_l = -W4_CAL_ENC_SIGN_R;
    w4_config.imu_sign       = W4_CAL_IMU_SIGN;
    w4_config.imu_offset_rad = W4_CAL_IMU_OFFSET_RAD;
#ifdef W4_CALIBRATED
    w4_config.verified          = true;
    w4_config.encoders_verified = true;
    w4_config.imu_axes_verified = true;
#endif
}
