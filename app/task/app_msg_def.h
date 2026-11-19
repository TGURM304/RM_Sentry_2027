//
// Created by wdp on 2026/11/19.
//

#ifndef TROBOT_APP_MSG_DEF_H
#define TROBOT_APP_MSG_DEF_H
#include <cstdint>

struct ChassisCommand {
    float vx = 0.0f;           // m/s，向前为正
    float vy = 0.0f;           // m/s，向左为正
    float wz = 0.0f;           // rad/s，逆时针为正
    float relative_yaw = 0.0f; // rad，底盘相对驾驶参考系的角度
    std::uint8_t enable = 0;
} __attribute__((packed));

struct ChassisStatus {
    std::uint8_t motor_ready_flag = 0;
    std::uint8_t enabled = 0;
} __attribute__((packed));

#endif //TROBOT_APP_MSG_DEF_H
