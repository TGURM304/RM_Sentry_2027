#include "smc_control.h"

#include <algorithm>
#include <cmath>

void yaw_smc::init(const param_t& param) {
    param_ = param;
    reset(0.0f);
}

void yaw_smc::reset(float target_rad) {
    target_last_ = target_rad;
    target_speed_ = 0.0f;

    error = 0.0f;
    error_dot = 0.0f;
    s = 0.0f;
    output = 0.0f;
}

float yaw_smc::update(float angle_rad,
                      float speed_rad_s,
                      float target_rad,
                      float dt_ms) {
    const float inv_dt = 1000.0f / dt_ms;

    // rad → °，按秒计算目标速度和加速度。
    const float target_speed =
        std::remainder(target_rad - target_last_, 6.2831853f)
        * 57.2957795f * inv_dt;

    const float target_accel =
        (target_speed - target_speed_) * inv_dt;

    target_last_ = target_rad;
    target_speed_ = target_speed;

    // 沿用原控制器的误差符号：当前值减目标值。
    error =
        std::remainder(angle_rad - target_rad, 6.2831853f)
        * 57.2957795f;

    error_dot = speed_rad_s * 57.2957795f - target_speed;

    float surface_slope = param_.c;

    if (std::fabs(error) < 1.0f) {
        s = error_dot + param_.c * error;
    } else {
        const float exponent = param_.q / param_.p;
        const float error_power = std::copysign(
            std::pow(std::fabs(error), exponent),
            error
        );

        s = error_dot + param_.c * error_power;
        surface_slope = param_.c * exponent * error_power / error;
    }

    output = param_.output_gain * (
        target_accel
        - surface_slope * error_dot
        - param_.k * s
        - param_.epsilon * std::clamp(s, -1.0f, 1.0f)
    );

    output = std::clamp(output, -param_.u_max, param_.u_max);
    return output;
}