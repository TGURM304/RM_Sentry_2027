#pragma once

#include "host_comm.hpp"

namespace host_usb {
    using host_comm::receive;
    using host_comm::receive_raw;
    using host_comm::stats;

    bool init();
    // 由同一个任务周期调用。
    void process_rx();
    bool send_raw(std::uint16_t id, host_comm::bytes payload);

    template <typename T>
    bool send(const T& packet) {
        return send_raw(T::ID, host_comm::detail::outgoing(packet));
    }
}
