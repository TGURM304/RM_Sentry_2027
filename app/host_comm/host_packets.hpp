#pragma once

#include <cstdint>

namespace host_packets {
    // 每种包使用唯一的 ID，按传输方向从对应范围选取，其余范围保留。
    // 0x100–0x1FF：下位机 → 上位机；0x200–0x2FF：上位机 → 下位机。
#pragma pack(push, 1)
    struct Imu {
        static constexpr std::uint16_t ID = 0x101;
        float raw_accel[3]{}; // m/s²
        float raw_gyro[3]{}; // rad/s
        float temperature{}; // °C
        float accel[3]{}; // m/s²
        float gyro[3]{}; // rad/s
        float quaternion[4]{}; // w, x, y, z
        float roll{}, pitch{}, yaw{}; // rad
        float yaw_total_angle{}; // rad
    };
#pragma pack(pop)
}
