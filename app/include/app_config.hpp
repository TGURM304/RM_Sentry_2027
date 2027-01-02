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
    inline constexpr float PI         = 3.14159265358979323846f;
    inline constexpr float TWO_PI     = 6.28318530717958647692f;
    inline constexpr float HALF_PI    = 1.57079632679489661923f;
    inline constexpr float SQRT_2     = 1.41421356237309504880f;
    inline constexpr float DEG_TO_RAD = 0.01745329251994329577f;
    inline constexpr float RAD_TO_DEG = 57.2957795130823208768f;

    // 将角度归一化到 [-π, π)。
    inline float wrap_angle(float angle) {
        angle = std::remainder(angle, TWO_PI);
        return angle >= PI ? angle - TWO_PI : angle;
    }

    // 将单圈角度展开到最接近上一次连续角度的位置。
    inline float unwrap_angle(float angle, float previous_angle) {
        return previous_angle + wrap_angle(angle - previous_angle);
    }

    //现实数据（待标定）（底盘）
    inline constexpr float WHEEL_RADIUS = 0.048f;// 车轮半径
    inline constexpr float WHEEL_OFFSET = 0.240f;// 距离中心距离
    inline constexpr float WHEEL_OFFSET_XY = WHEEL_OFFSET / SQRT_2;// 舵轴横向偏距，约 0.169705627485 m。
    inline constexpr float STEER_COUNT_TO_RAD =TWO_PI / 8192.0f;//底盘刻度转化角度
    inline constexpr float RPM_TO_MPS =TWO_PI * WHEEL_RADIUS * 187.0f / (60.0f * 3591.0f);//rpm转m/s

    inline constexpr float STEER_ZERO[4] = {
        7812.0f * STEER_COUNT_TO_RAD,
        6432.0f * STEER_COUNT_TO_RAD,
        3086.0f * STEER_COUNT_TO_RAD,
        7849.0f * STEER_COUNT_TO_RAD
    };

    inline constexpr float DRIVE_DIRECTION[4] = {
        1.0f, 1.0f, -1.0f, 1.0f
    };// 驱动方向修正，沿当前舵向前进为正，取 +1 或 -1。

    inline constexpr float CHASSIS_SPEED_DEADBAND = 0.01f; // m/s，平移分量死区，待标定
    inline constexpr float CHASSIS_WZ_DEADBAND = 0.05f;    // rad/s，旋转速度死区，待标定
    inline constexpr float STEER_COS_DEADBAND = 0.05f;     // rad，取消余弦降速的小误差区

    // 旋转补偿时间
    inline constexpr float ROTATION_COMPENSATION_TIME = 0.06f;

    // 云台编码器机械零位，单位 rad
    inline constexpr float BIG_YAW_ZERO_RAD = 0.602f;
    inline constexpr float SMALL_YAW_ZERO_RAD = 3.15f;
    inline constexpr float PITCH_ZERO_RAD = 0.50427f; // 水平零位待标定，仅用于关节反馈

    // INS 俯仰目标限位与前馈衰减区，单位 rad
    inline constexpr float PITCH_MIN_RAD = -0.35f;
    inline constexpr float PITCH_MAX_RAD = 0.37f;
    inline constexpr float PITCH_SOFT_ZONE_RAD = 0.08f;
    static_assert(PITCH_MIN_RAD < PITCH_MAX_RAD && PITCH_SOFT_ZONE_RAD > 0.0f);

    // 小 yaw 相对大 yaw 机械限位与前馈衰减区（±50°），单位 rad
    inline constexpr float SMALL_YAW_MIN_RAD = -50.0f * DEG_TO_RAD;
    inline constexpr float SMALL_YAW_MAX_RAD = 50.0f * DEG_TO_RAD;
    inline constexpr float SMALL_YAW_SOFT_ZONE_RAD = 0.10f;
    static_assert(SMALL_YAW_MIN_RAD < SMALL_YAW_MAX_RAD && SMALL_YAW_SOFT_ZONE_RAD > 0.0f);

    // HOST 模式底盘速度安全限幅，防止异常上位机指令直接饱和轮速
    inline constexpr float HOST_CHASSIS_MAX_SPEED_MPS = 3.0f;
    inline constexpr float HOST_CHASSIS_MAX_WZ_RADPS = 8.0f;
    static_assert(HOST_CHASSIS_MAX_SPEED_MPS > 0.0f && HOST_CHASSIS_MAX_WZ_RADPS > 0.0f);

    // 云台 → 底盘
    struct GimbalToChassis {
        float vx{};           // m/s，驾驶参考系下向前为正
        float vy{};           // m/s，驾驶参考系下向左为正
        float wz{};           // rad/s，俯视逆时针为正
        float relative_yaw{}; // rad，底盘相对驾驶参考系的角度
    } __attribute__((packed));

    struct ChassisMotorState {
        float angle{};                // rad，编码器轴单圈绝对角度，[0, 2π)
        float speed{};                // rad/s，输出轴角速度，保留电机原始方向
        float current{};              // A，反馈电流
        std::uint8_t temperature{};    // °C
        std::uint8_t online{};         // 1：已收到反馈且距今不超过 100 ms；0：未收到或超时
    } __attribute__((packed));

    // 底盘 → 云台；数组顺序：左前、左后、右后、右前。
    struct ChassisToGimbal {
        std::uint8_t motors_online{}; // 1：八个电机反馈均未超时；0：尚未确认或存在超时
        ChassisMotorState drive[4]{};
        ChassisMotorState steer[4]{};
        float wz{}; // 下板实测底盘角速度，rad/s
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
