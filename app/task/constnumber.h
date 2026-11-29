#ifndef TROBOT_CONSTNUMBER_H
#define TROBOT_CONSTNUMBER_H

#include <math.h>

static const float pi         = 3.14159265358979323846f;
static const float two_pi     = 6.28318530717958647692f;
static const float half_pi    = 1.57079632679489661923f;
static const float sqrt2      = 1.41421356237309504880f;
static const float deg_to_rad = 0.01745329251994329577f;
static const float rad_to_deg = 57.2957795130823208768f;

// 将角度归一化到 [-π, π)。
static inline float wrap_angle(float angle) {
    angle = remainderf(angle, two_pi);
    return angle >= pi ? angle - two_pi : angle;
}

// 将单圈角度展开到最接近上一次连续角度的位置。
static inline float unwrap_angle(float angle, float previous_angle) {
    return previous_angle + wrap_angle(angle - previous_angle);
}

//现实数据（待标定）（底盘）
static const float wheel_radius = 0.048f;// 车轮半径
static const float wheel_offset = 0.240f;// 距离中心距离
static const float wheel_offset_xy = wheel_offset / sqrt2;// 舵轴横向偏距，约 0.169705627485 m。
static const float STEER_COUNT_TO_RAD =two_pi / 8192.0f;//底盘刻度转化角度
static const float RPM_TO_MPS =two_pi * wheel_radius * 187.0f / (60.0f * 3591.0f);//rpm转m/s

static const float steer_zero[4] = {
    7812.0f * STEER_COUNT_TO_RAD,
    6432.0f * STEER_COUNT_TO_RAD,
    3086.0f * STEER_COUNT_TO_RAD,
    1705.0f * STEER_COUNT_TO_RAD
};

static const float drive_direction[4] = {
    -1.0f, 1.0f, -1.0f, -1.0f
};// 驱动方向修正，沿当前舵向前进为正，取 +1 或 -1。

static const float chassis_speed_deadband = 0.01f; // m/s，平移分量死区，待标定
static const float chassis_wz_deadband = 0.05f;    // rad/s，旋转速度死区，待标定
static const float steer_cos_deadband = 0.05f;     // rad，取消余弦降速的小误差区

// 旋转补偿时间，单位 s；暂设为 0，实车后调整。
static const float rotation_compensation_time = 0.0f;

#endif // TROBOT_CONSTNUMBER_H

