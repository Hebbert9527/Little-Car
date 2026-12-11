/* Dual-wheel quadrature odometry and IMU heading fusion (rear-forward chassis). */
#include "w4_nav.h"
#include "w4_wheel_speed.h"
#include <math.h>

bool W4Encoder_TakeDelta(W4EncoderDelta *out) {
    static uint16_t previous_left, previous_right;
    static bool have_previous;
    if (!out) return false;
    uint16_t left, right;
    bool ready = W4Port_ReadEncoderCounts(&left, &right);
    *out = (W4EncoderDelta){.stamp_ms = W4Port_Millis(), .valid = ready};
    if (ready) {
        if (have_previous) {
            int32_t left_delta = W4WheelSpeed_CountDelta(left, previous_left);
            int32_t right_delta = W4WheelSpeed_CountDelta(right, previous_right);
            /* Rear-forward chassis swaps logical left/right; calibration negates sign. */
            out->left_delta = right_delta;
            out->right_delta = left_delta;
        }
        previous_left = left; previous_right = right;
    }
    have_previous = ready;
    return ready;
}

bool W4Pose_Update(uint32_t now, const W4EncoderDelta *e, float dt, float *vl, float *vr) {
    static bool imu_fallback;
    static uint8_t still_ticks;
    W4ImuSample i;
    bool have_imu = W4Imu_GetSnapshot(&i);
    now = W4Port_Millis();
    if (!e->valid || !W4HardwareReady()) return false;
    if (!isfinite(dt) || dt <= 0.0f || dt > 0.1f) dt = 0.01f;
    bool imu_ok = have_imu && i.valid && i.calibrated && now - i.stamp_ms <= 200U &&
                  isfinite(i.heading_rad) && isfinite(i.gz_rad_s);
    float dr = (float)e->right_delta * w4_config.encoder_sign_r * W4_PI *
               w4_config.diameter_r_m / w4_config.cpr_r;
    float dl = (float)e->left_delta * w4_config.encoder_sign_l * W4_PI *
               w4_config.diameter_l_m / w4_config.cpr_l;
    *vr = dr / dt; *vl = dl / dt;
    if (!isfinite(*vl) || !isfinite(*vr) || fabsf(*vl) > 2.5f || fabsf(*vr) > 2.5f) return false;
    W4Pose p; W4Pose_GetSnapshot(&p);
    if (!p.valid) { still_ticks = 0; return false; } /* reset explicitly at physical start */
    if (e->left_delta == 0 && e->right_delta == 0) {
        if (still_ticks < 20U) ++still_ticks;
    } else {
        still_ticks = 0;
    }
    float ds = 0.5f * (dl + dr);
    float da;
    if (imu_ok) {
        if (imu_fallback) {
            /* Re-anchor IMU offset to encoder-integrated heading so recovery never jumps. */
            w4_config.imu_offset_rad = W4Wrap(p.theta_rad - i.heading_rad * w4_config.imu_sign);
            imu_fallback = false;
        }
        /* ZUPT: when both wheels have zero counts for >=50 ms and gyro rate is
           within stationary thermal drift (<1.2 deg/s), hold heading and absorb
           any accumulated gyro bias drift so parked scans never smear walls. */
        if (still_ticks >= 5U && fabsf(i.gz_rad_s) < (1.2f * W4_PI / 180.0f)) {
            w4_config.imu_offset_rad = W4Wrap(p.theta_rad - i.heading_rad * w4_config.imu_sign);
        } else {
            float yaw = i.gz_rad_s * w4_config.imu_sign;
            da = yaw * dt;
            float mid = p.theta_rad + da * 0.5f;
            p.x_m += ds * cosf(mid); p.y_m += ds * sinf(mid);
            float predicted = W4Wrap(p.theta_rad + da);
            float heading = W4Wrap(i.heading_rad * w4_config.imu_sign + w4_config.imu_offset_rad);
            p.theta_rad = W4Wrap(predicted + (dt / (0.5f + dt)) * W4Wrap(heading - predicted));
        }
    } else {
        /* Seamless dual-encoder dead-reckoning during transient I2C/IMU glitches. */
        imu_fallback = true;
        da = (dr - dl) / w4_config.track_m;
        float mid = p.theta_rad + da * 0.5f;
        p.x_m += ds * cosf(mid); p.y_m += ds * sinf(mid);
        p.theta_rad = W4Wrap(p.theta_rad + da);
    }
    p.stamp_ms = now;
    if (!isfinite(p.x_m) || !isfinite(p.y_m) || !isfinite(p.theta_rad) ||
        fabsf(p.x_m) > 5.3f || fabsf(p.y_m) > 5.3f) return false;
    uint32_t k = W4Port_Lock(); w4_nav.pose = p; W4Port_Unlock(k);
    return true;
}
