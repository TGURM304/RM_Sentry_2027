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

#endif // TROBOT_CONSTNUMBER_H