#include "host_uart.hpp"
#include "bsp/time.h"
#include "task.h"
#include <algorithm>

namespace host_uart {
    namespace comm = host_comm;
    using comm::detail::critical;

    struct channel {
        comm::detail::fifo queue;
        comm::detail::stream parser;
        std::uint32_t last_rx{}, idle_ms{};
        bool claimed{}, ready{}, gap{};
    };

    static comm::detail::ports<channel, BSP_UART_DEVICE_COUNT, comm::max_uart_ports> ports;

    static void input(bsp_uart_e port, const std::uint8_t* data, std::size_t size) {
        if (!size) return;
        auto& c = *ports.by_port[port];
        critical lock;
        comm::detail::count(&comm::counters::rx_bytes, size);
        c.last_rx = xTaskGetTickCountFromISR() * portTICK_PERIOD_MS;
        if (size > c.queue.data.size() - c.queue.used) {
            c.queue.used = 0;
            c.gap = true;
            comm::detail::count(&comm::counters::overflow);
        }
        if (size <= c.queue.data.size()) c.queue.push({data, size});
    }

    bool init(bsp_uart_e port, std::uint32_t baudrate) {
        if (!baudrate || static_cast<unsigned>(port) >= BSP_UART_DEVICE_COUNT) return false;
        auto* c = ports.claim(port);
        if (!c) return false;
        // Allow a full DMA delivery at the selected baud rate plus scheduling margin.
        c->idle_ms = 50 + 12000u * BSP_UART_BUFFER_SIZE / baudrate;
        const bool ok = bsp_uart_set_baudrate(port, baudrate) == BSP_STATUS_OK &&
            bsp_uart_set_callback(port, input) == BSP_STATUS_OK;
        return ports.finish(port, ok);
    }

    bool send_raw(bsp_uart_e port, std::uint16_t id, comm::bytes payload) {
        bool ready;
        {
            critical lock;
            ready = static_cast<unsigned>(port) < BSP_UART_DEVICE_COUNT &&
                ports.by_port[port] && ports.by_port[port]->ready;
        }
        comm::detail::frame frame;
        const auto size = ready ? comm::detail::encode(id, payload, frame) : 0;
        static_assert(comm::max_frame <= BSP_UART_BUFFER_SIZE);
        if (size && bsp_uart_send_async(port, frame.data(), size) == BSP_STATUS_OK) return true;
        comm::detail::count(&comm::counters::tx_failed);
        return false;
    }

    void process_rx() {
        std::uint8_t chunk[128];
        for (auto& c : ports.storage) {
            std::size_t budget;
            {
                critical lock;
                budget = c.ready ? c.queue.used : 0;
            }
            while (budget) {
                std::size_t n;
                {
                    critical lock;
                    if (c.gap) {
                        c.parser.used = 0;
                        c.gap = false;
                    }
                    n = std::min({budget, c.queue.used, sizeof(chunk)});
                    if (!n) break;
                    c.queue.pop({chunk, n});
                }
                c.parser.input({chunk, n});
                budget -= n;
            }
            if (c.parser.used) {
                bool expired;
                {
                    critical lock;
                    expired = !c.queue.used && bsp_time_get_ms() - c.last_rx >= c.idle_ms;
                }
                if (expired) c.parser.scan(true);
            }
        }
    }
}
