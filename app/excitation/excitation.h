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

typedef struct {
    float initial;       // 阶跃前的值
    float amplitude;     // 阶跃增量，可正可负
    uint32_t time;       // 阶跃发生时间，ms
    uint32_t count;
} step_t;

// 每 1 ms 调用一次。
static inline void step_excitation (step_t *step, float *target)
{
    *target = step->initial +
              (step->count >= step->time ? step->amplitude : 0.0f);

    if (step->count < step->time) {
        ++step->count;
    }
}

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
