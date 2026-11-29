#ifndef TROBOT_SMC_CONTROL_H
#define TROBOT_SMC_CONTROL_H

#pragma once

class yaw_smc {
public:
    struct param_t {
        float c = 0.0f;
        float k = 0.0f;

        float q = 21.0f;
        float p = 27.0f;

        float epsilon = 0.0f;
        float output_gain = 0.0f; // 输出单位 / (°/s²)
        float u_max = 0.0f;       // 与电机控制接口使用相同单位
    };

    void init(const param_t& param);

    // 清零观测量。
    void reset();

    // 输入依次为 rad、rad/s、rad、rad/s、rad/s²；后两项前馈默认 0。
    float update(float angle_rad,
                 float speed_rad_s,
                 float target_rad,
                 float target_speed_rad_s = 0.0f,
                 float target_accel_rad_s2 = 0.0f);

    float error = 0.0f;      // °
    float error_dot = 0.0f;  // °/s
    float s = 0.0f;          // 滑模面
    float output = 0.0f;     // 最终控制输出

private:
    param_t param_{};
};

#endif //TROBOT_SMC_CONTROL_H
