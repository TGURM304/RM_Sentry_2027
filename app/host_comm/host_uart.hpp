#pragma once

#include "bsp/uart.h"
#include "host_comm.hpp"

namespace host_uart {
    using host_comm::receive;
    using host_comm::receive_raw;
    using host_comm::stats;

    bool init(bsp_uart_e port, std::uint32_t baudrate);
    // 串口中断只缓存字节。由同一个任务周期调用，每个串口本轮最多处理开始检查它时已缓存的字节数。
    void process_rx();
    bool send_raw(bsp_uart_e port, std::uint16_t id, std::span<const std::uint8_t> payload);

    template <typename T>
    bool send(bsp_uart_e port, const T& packet) {
        return send_raw(port, T::ID, host_comm::detail::outgoing(packet));
    }
}
