//
// Created by wdp on 2026/11/24.
//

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

    // 开始控制前，用当前目标角度初始化历史量，单位 rad。
    void reset(float target_rad);

    // 输入依次为 rad、rad/s、rad、ms，dt_ms 必须大于 0。
    float update(float angle_rad,
                 float speed_rad_s,
                 float target_rad,
                 float dt_ms = 1.0f);

    float error = 0.0f;      // °
    float error_dot = 0.0f;  // °/s
    float s = 0.0f;          // 滑模面
    float output = 0.0f;     // 最终控制输出

private:
    param_t param_{};
    float target_last_ = 0.0f;   // rad
    float target_speed_ = 0.0f;  // °/s
};

#endif //TROBOT_SMC_CONTROL_H
