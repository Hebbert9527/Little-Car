#include "w4_nav.h"
#ifdef W4_MAZE
#include "w4_maze.h"
#endif
#include "w4_wheel_speed.h"
#include <math.h>

static float requested[2];
static int direction[2];
static uint32_t zero_since[2];
static bool zero_valid[2];
static float filtered_speed[2], startup_seconds[2], quiet_seconds[2], wheel_integral[2], travel_error_m;
static bool wheel_started[2];
static W4Pid wheel_difference_pid;
static float differential_duty;
/* Mean duty during the matched 90 RPM bench runs, by physical motor. */
static const float duty_at_90_rpm[2] = {0.272f, 0.320f};
static float left_pivot_assist_duty;
static const float left_pivot_assist_limit = 0.60f;
/* Loaded ground duty-to-speed feedforward near 0.18 m/s (logical left/right). */
static const float ground_duty_per_mps[2] = {
    0.3620f / 0.20497f - 0.008f / 0.18f,
    0.3893f / 0.19687f,
};

static float clamp(float x, float a) { return fmaxf(-a, fminf(a, x)); }

static void reset_wheel(unsigned wheel) {
    filtered_speed[wheel] = startup_seconds[wheel] = quiet_seconds[wheel] = wheel_integral[wheel] = 0;
    wheel_started[wheel] = false;
}

void W4Motor_SetWheelSpeeds(float l, float r) {
    if (!isfinite(l) || !isfinite(r)) { requested[0] = requested[1] = 0; return; }
    requested[0] = clamp(l, w4_config.max_wheel);
    requested[1] = clamp(r, w4_config.max_wheel);
}

void W4Motor_Stop(void) {
    uint32_t now = W4Port_Millis();
    requested[0] = requested[1] = 0;
    travel_error_m = 0;
    left_pivot_assist_duty = 0.0f;
    W4Pid_Reset(&wheel_difference_pid);
    differential_duty = 0.0f;
    for (unsigned j = 0; j < 2; ++j) {
        reset_wheel(j);
        if (!zero_valid[j]) { zero_since[j] = now; zero_valid[j] = true; }
    }
    W4Port_WritePwm(0, 0);
}

void W4Motor_Update(float vl, float vr, float dt, uint32_t now, bool fixed_distance) {
    float measured[2] = {vl, vr}, u[2] = {0, 0};
    float target[2] = {requested[0], requested[1]};
    const bool left_pivot = requested[0] < -0.03f && requested[1] > 0.03f;
    if (!left_pivot) left_pivot_assist_duty = 0.0f;

    if (!fixed_distance && requested[0] * requested[1] > 0.0f && dt > 0.0f && dt <= 0.03f) {
        /* Track the requested wheel differential to retain deliberate steering. */
        travel_error_m = clamp(travel_error_m +
            ((vl - vr) - (requested[0] - requested[1])) * dt, 0.07f);
        float limit = 0.5f * fminf(fabsf(requested[0]), fabsf(requested[1]));
        float trim = clamp(0.75f * travel_error_m, limit);
        target[0] = clamp(requested[0] - trim, w4_config.max_wheel);
        target[1] = clamp(requested[1] + trim, w4_config.max_wheel);
    } else {
        travel_error_m = 0;
    }

    for (unsigned j = 0; j < 2; ++j) {
        int sign = requested[j] > 0 ? 1 : requested[j] < 0 ? -1 : 0;
        if (!sign) {
            if (!zero_valid[j]) { zero_since[j] = now; zero_valid[j] = true; }
            reset_wheel(j);
            continue;
        }
        if (sign != direction[j]) {
            if (!zero_valid[j]) { zero_valid[j] = true; zero_since[j] = now; }
            reset_wheel(j);
            if (now - zero_since[j] < 50) continue;
            if (fabsf(measured[j]) > 0.02f) continue;
            direction[j] = sign;
        }
        zero_valid[j] = false;
        filtered_speed[j] += dt / (0.10f + dt) * (measured[j] - filtered_speed[j]);
        wheel_started[j] = wheel_started[j] || sign * filtered_speed[j] >= 0.018f;
        if (wheel_started[j] && fabsf(requested[j]) >= 0.03f && fabsf(measured[j]) < 0.003f) {
            quiet_seconds[j] += dt;
            if (quiet_seconds[j] >= 0.15f && sign * filtered_speed[j] < 0.018f) reset_wheel(j);
        } else {
            quiet_seconds[j] = 0.0f;
        }
        if (!wheel_started[j]) startup_seconds[j] += dt;
        float diameter = j == 0 ? w4_config.diameter_l_m : w4_config.diameter_r_m;
        float rpm_per_mps = 60.0f / (W4_PI * diameter);
        float target_rpm = fabsf(target[j]) * rpm_per_mps;
        unsigned physical_motor = 1u - j;
        float feedforward = 0.10f + (duty_at_90_rpm[physical_motor] - 0.10f) * target_rpm / 90.0f;
        /* Ground feedforward was measured near 0.18 m/s; above 0.18 m/s add a
           conservative linear slope (~0.85 duty per m/s) so PI closes smoothly
           to 0.40 m/s without startup overshoot. */
        float speed_mag = fabsf(target[j]);
        float high_speed_ff = 0.85f * fmaxf(0.0f, speed_mag - 0.18f);
        if (fixed_distance)
            feedforward = ground_duty_per_mps[j] * fminf(speed_mag, 0.18f) + high_speed_ff;
        if (fixed_distance && (w4_straight_cal.enabled
#ifdef W4_MAZE
            || W4Maze_Active(w4_nav.cmd_id)
#endif
            ))
            feedforward = w4_straight_cal.base[j] * fminf(speed_mag / 0.18f, 1.0f) + high_speed_ff;
        if (requested[0] * requested[1] < 0.0f)
            feedforward += fminf(0.10f, 2.0f * fmaxf(0.0f, speed_mag - 0.088f));
        feedforward = fminf(feedforward, w4_config.pwm_limit);
        float duty = W4WheelSpeed_CommandDutyLimited(target_rpm, sign * filtered_speed[j] * rpm_per_mps,
            dt, feedforward, w4_config.pwm_limit, &wheel_integral[j]);
        u[j] = sign * fminf(duty, w4_config.pwm_limit);
        if (!wheel_started[j] && fabsf(requested[j]) >= 0.03f && startup_seconds[j] < 1.0f) {
            if (physical_motor == 1u) u[j] = sign * fminf(w4_config.pwm_limit, 0.40f);
            else if (startup_seconds[j] >= 0.15f) u[j] = sign * 0.60f;
        }
        if (left_pivot && j == 0) {
            float target_speed = fabsf(target[j]);
            float measured_speed = sign * filtered_speed[j];
            if (left_pivot_assist_duty == 0.0f && startup_seconds[j] >= 0.15f)
                left_pivot_assist_duty = left_pivot_assist_limit;
            if (left_pivot_assist_duty > 0.0f) {
                if (measured_speed >= target_speed)
                    left_pivot_assist_duty = fmaxf(0.0f, left_pivot_assist_duty - 0.65f * dt);
                else if (measured_speed < 0.8f * target_speed)
                    left_pivot_assist_duty = fminf(left_pivot_assist_limit, left_pivot_assist_duty + 1.0f * dt);
                u[j] = sign * fmaxf(fabsf(u[j]), left_pivot_assist_duty);
            }
        }
    }

    if (requested[0] > 0.0f && requested[1] > 0.0f) {
        float wanted = 0.0f;
        float limit = w4_config.pwm_limit;
        bool saturated = fmaxf(u[0], u[1]) >= limit - 0.01f;
        bool moving = filtered_speed[0] >= 0.06f && filtered_speed[1] >= 0.06f;
        if (saturated && moving) {
            float error = (requested[0] - requested[1]) - (filtered_speed[0] - filtered_speed[1]);
            wanted = W4Pid_Update(&wheel_difference_pid, error, dt, 0.9f, 1.15f, 0.0f, 0.07f);
        } else {
            W4Pid_Reset(&wheel_difference_pid);
        }
        differential_duty += clamp(wanted - differential_duty, 0.12f * dt);
        if (moving) {
            u[0] = fmaxf(0.0f, u[0] - fmaxf(0.0f, -differential_duty));
            u[1] = fmaxf(0.0f, u[1] - fmaxf(0.0f, differential_duty));
        }
    } else {
        W4Pid_Reset(&wheel_difference_pid);
        differential_duty = 0.0f;
    }

    /* Check STOP and commit both PWM values in one critical section (rear-forward swap). */
    uint32_t key = W4Port_Lock();
    if (w4_stop_pending) W4Port_WritePwm(0, 0);
    else W4Port_WritePwm(-u[1], -u[0]);
    W4Port_Unlock(key);
}
