//
// Created by wdp on 2026/11/21.
//

#ifndef TROBOT_EXCITATION_H
#define TROBOT_EXCITATION_H
#include <stdint.h>

typedef struct {
    uint8_t index;
    uint32_t count;       // 当前频点经过时间，ms
    float frequency;      // Hz
} sweep_state_t;

typedef struct {
    sweep_state_t state;
    float amplitude_low;  // 低于 5 Hz 的幅值
    float amplitude;      // 5 Hz 及以上的幅值
} yaw_sweep_t;

typedef struct {
    sweep_state_t state;
    float amplitude;      // 角度偏移幅值，rad
} pitch_sweep_t;

#ifdef __cplusplus
extern "C" {
#endif

float dm4310_sweep(yaw_sweep_t *sweep);   // 返回力矩指令，N·m
float gm6020_sweep(yaw_sweep_t *sweep);   // 返回原始电流控制值
float pitch_sweep(pitch_sweep_t *sweep); // 返回角度偏移，rad

#ifdef __cplusplus
}
#endif

#endif //TROBOT_EXCITATION_H
