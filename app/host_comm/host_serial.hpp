#pragma once

#include "host_comm.hpp"
#include "bsp/uart.h"

enum host_cdc_port { E_USB_CDC_0 = BSP_UART_DEVICE_COUNT };

namespace host_serial {
    using host_comm::receive;
    using host_comm::receive_raw;
    using host_comm::stats;

    bool init(bsp_uart_e port, std::uint32_t baudrate);
    bool init(host_cdc_port port);
    // 由同一个任务周期调用，处理本轮开始时缓存的字节。
    void process_rx();
    bool send_raw(std::uint16_t id, host_comm::bytes payload);

    template <typename T>
    bool send(const T& packet) {
        return send_raw(T::ID, host_comm::detail::outgoing(packet));
    }
}
