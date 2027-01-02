#include "host_serial.hpp"
#include "bsp/usb.h"
#include "task.h"
#include <algorithm>

namespace host_serial {
    namespace detail = host_comm::detail;
    static detail::fifo queue;
    static detail::stream parser;
    static int active_port = -1;
    static bool initializing{}, gap{};
    static std::uint32_t session{}, last_rx{}, idle_ms{};

    static void sync_session() {
        const auto current = bsp_serial_session(E_USB_CDC_0);
        if (session == current) return;
        session = current;
        queue.used = 0;
        gap = true;
    }

    static void buffer_input(const std::uint8_t* data, std::size_t size) {
        if (!size) return;
        last_rx = xTaskGetTickCountFromISR() * portTICK_PERIOD_MS;
        detail::count(&host_comm::counters::rx_bytes, size);
        if (size > queue.data.size() - queue.used) {
            queue.used = 0;
            gap = true;
            detail::count(&host_comm::counters::overflow);
        }
        if (size <= queue.data.size()) queue.push({data, size});
    }

    static void uart_input(bsp_uart_e, const std::uint8_t* data, std::size_t size) {
        detail::critical lock;
        buffer_input(data, size);
    }

    static void cdc_input(bsp_serial_t, const std::uint8_t* data, std::size_t size) {
        detail::critical lock;
        sync_session();
        buffer_input(data, size);
    }

    static bool claim() {
        detail::critical lock;
        if (active_port >= 0 || initializing) return false;
        initializing = true;
        return true;
    }

    static bool finish(int port, std::uint32_t timeout, bool ok) {
        detail::critical lock;
        if (ok) {
            active_port = port;
            idle_ms = timeout;
        }
        initializing = false;
        return ok;
    }

    bool init(bsp_uart_e port, std::uint32_t baudrate) {
        if (static_cast<unsigned>(port) >= BSP_UART_DEVICE_COUNT || !baudrate || !claim()) return false;
        const bool ok = bsp_uart_set_baudrate(port, baudrate) == BSP_STATUS_OK &&
            bsp_uart_set_callback(port, uart_input) == BSP_STATUS_OK;
        return finish(port, 50 + 12000u * BSP_UART_BUFFER_SIZE / baudrate, ok);
    }

    bool init(bsp_serial_t port) {
        if (port != E_USB_CDC_0 || !claim()) return false;
        const bool ok = bsp_usb_cdc_count() != 0 &&
            bsp_serial_set_callback(port, cdc_input) == BSP_STATUS_OK;
        return finish(port, 50, ok);
    }

    void process_rx() {
        std::size_t budget;
        {
            detail::critical lock;
            if (active_port < 0) return;
            budget = queue.used;
        }
        std::uint8_t chunk[128];
        for (;;) {
            std::size_t n;
            bool expired = false;
            {
                detail::critical lock;
                if (active_port == E_USB_CDC_0) sync_session();
                if (gap) {
                    parser.used = 0;
                    gap = false;
                }
                n = std::min({budget, queue.used, sizeof(chunk)});
                if (n) queue.pop({chunk, n});
                else if (parser.used && !queue.used)
                    expired = xTaskGetTickCount() * portTICK_PERIOD_MS - last_rx >= idle_ms;
            }
            if (!n) {
                if (expired) parser.scan(true);
                return;
            }
            parser.input({chunk, n});
            budget -= n;
        }
    }

    bool send_raw(std::uint16_t id, host_comm::bytes payload) {
        static_assert(host_comm::max_frame <= BSP_UART_BUFFER_SIZE &&
            host_comm::max_frame <= BSP_USB_CDC_BUFFER_SIZE);
        int port;
        {
            detail::critical lock;
            port = active_port;
        }
        detail::frame frame;
        const auto size = port < 0 ? 0 : detail::encode(id, payload, frame);
        if (size) {
            const auto status = port == E_USB_CDC_0
                                    ? bsp_usb_cdc_send(frame.data(), size)
                                    : bsp_uart_send_async(static_cast<bsp_uart_e>(port), frame.data(), size);
            if (status == BSP_STATUS_OK) return true;
        }
        detail::count(&host_comm::counters::tx_failed);
        return false;
    }
}
