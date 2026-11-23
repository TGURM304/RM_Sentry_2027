//
// Created by Interweave on 2026/11/22.
//
#include "utils/os.h"
#include "host_uart.hpp"
#include "host_packets.hpp"
#include "ins/ins.h"

#include "app_config.hpp"
#include "utils/vofa.h"

[[noreturn]] void gimbal_task(void* args) {
    BSP_ASSERT(host_uart::init(E_UART_1, 2000000));
    auto wake = xTaskGetTickCount();
    for (;;) {
        // 上位机通信
        host_uart::process_rx();
        const auto data = ins::state();
        host_packets::Imu packet{};
        for (unsigned i = 0; i < 3; ++i) {
            packet.raw_accel[i] = data.raw.accel[i];
            packet.raw_gyro[i] = data.raw.gyro[i];
            packet.accel[i] = data.accel[i];
            packet.gyro[i] = data.gyro[i];
        }
        packet.temperature = data.raw.temp;
        for (unsigned i = 0; i < 4; ++i) packet.quaternion[i] = data.q[i];
        packet.roll = data.roll;
        packet.pitch = data.pitch;
        packet.yaw = data.yaw;
        packet.yaw_total_angle = data.yaw_total_angle;
        host_uart::send(E_UART_1, packet);


        // vofa部分
        // vofa::send(E_UART_1, packet.roll, packet.pitch, packet.yaw, packet.yaw_total_angle);
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1));
    }
}
