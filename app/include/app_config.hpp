//
// Created by Interweave on 2026/11/3.
//

#ifndef TROBOT_CONFIG_HPP
#define TROBOT_CONFIG_HPP

#include <cstdint>
#include <cmath>

// Warn: 特化机器人代码前，必须修改此处
#define ROBOT_BRIEF "Sentry"

// 底盘
// #define COMPILE_CHASSIS

// 云台
#define COMPILE_GIMBAL

// 若不是同时编译云台和底盘，则启用双控制器选项
#if !(defined(COMPILE_CHASSIS) && defined(COMPILE_GIMBAL))
#define USE_DUAL_CONTROLLER
#endif

namespace app {
    inline constexpr float pi         = 3.14159265358979323846f;
    inline constexpr float two_pi     = 6.28318530717958647692f;
    inline constexpr float half_pi    = 1.57079632679489661923f;
    inline constexpr float sqrt2      = 1.41421356237309504880f;
    inline constexpr float deg_to_rad = 0.01745329251994329577f;
    inline constexpr float rad_to_deg = 57.2957795130823208768f;

    // 将角度归一化到 [-π, π)。
    inline float wrap_angle(float angle) {
        angle = std::remainder(angle, two_pi);
        return angle >= pi ? angle - two_pi : angle;
    }

    // 将单圈角度展开到最接近上一次连续角度的位置。
    inline float unwrap_angle(float angle, float previous_angle) {
        return previous_angle + wrap_angle(angle - previous_angle);
    }

    //现实数据（待标定）（底盘）
    inline constexpr float wheel_radius = 0.048f;// 车轮半径
    inline constexpr float wheel_offset = 0.240f;// 距离中心距离
    inline constexpr float wheel_offset_xy = wheel_offset / sqrt2;// 舵轴横向偏距，约 0.169705627485 m。
    inline constexpr float STEER_COUNT_TO_RAD =two_pi / 8192.0f;//底盘刻度转化角度
    inline constexpr float RPM_TO_MPS =two_pi * wheel_radius * 187.0f / (60.0f * 3591.0f);//rpm转m/s

    inline constexpr float steer_zero[4] = {
        7812.0f * STEER_COUNT_TO_RAD,
        6432.0f * STEER_COUNT_TO_RAD,
        3086.0f * STEER_COUNT_TO_RAD,
        1705.0f * STEER_COUNT_TO_RAD
    };

    inline constexpr float drive_direction[4] = {
        -1.0f, 1.0f, -1.0f, -1.0f
    };// 驱动方向修正，沿当前舵向前进为正，取 +1 或 -1。

    inline constexpr float chassis_speed_deadband = 0.01f; // m/s，平移分量死区，待标定
    inline constexpr float chassis_wz_deadband = 0.05f;    // rad/s，旋转速度死区，待标定
    inline constexpr float steer_cos_deadband = 0.05f;     // rad，取消余弦降速的小误差区

    // 旋转补偿时间，单位 s；暂设为 0，实车后调整。
    inline constexpr float rotation_compensation_time = 0.0f;

    // 上下板通信
    struct ChassisCommand {
        float vx = 0.0f;           // m/s，向前为正
        float vy = 0.0f;           // m/s，向左为正
        float wz = 0.0f;           // rad/s，逆时针为正
        float relative_yaw = 0.0f; // rad，底盘相对驾驶参考系的角度
    } __attribute__((packed));

    struct ChassisStatus {
        std::uint8_t motor_ready_flag = 0;
    } __attribute__((packed));

    // 用于里程计
    struct WheelFeedback {
        // 舵向角度，单位 rad
        float steer_angle[4]{};

        // 驱动电机实际速度，单位 rad/s(?
        float drive_speed[4]{};

        // 采样时间戳，单位 ms
        std::uint32_t timestamp = 0;
    };
}

#endif //TROBOT_CONFIG_HPP
