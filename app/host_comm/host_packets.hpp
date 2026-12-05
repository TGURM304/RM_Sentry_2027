#pragma once

#include <cstdint>

namespace host_packets {
    // 每种包使用唯一的 ID，按传输方向从对应范围选取，其余范围保留。
    // 0x100–0x1FF：下位机 → 上位机；0x200–0x2FF：上位机 → 下位机。
#pragma pack(push, 1)
    struct Imu {
        static constexpr std::uint16_t ID = 0x101;

        std::uint32_t timestamp{}; // 下位机状态快照时间，ms

        float accel[3]{}; // m/s²
        float gyro[3]{}; // rad/s
        float quaternion[4]{}; // w, x, y, z
    };

    struct GimbalState {
        static constexpr std::uint16_t ID = 0x102;

        std::uint32_t timestamp{}; // 下位机状态快照时间，ms
    };

    struct GimbalCommand {
        static constexpr std::uint16_t ID = 0x201;

        std::uint8_t valid{}; // 0：无目标，1：锁定
        std::uint8_t fire{};  // 0：停火，1：开火
        float yaw{};          // rad
        float pitch{};        // rad
        float yaw_vel{};      // rad/s
        float pitch_vel{};    // rad/s
    };

#pragma pack(pop)
}
