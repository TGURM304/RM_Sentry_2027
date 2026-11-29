#include "host_usb.hpp"
#include "bsp/usb.h"
#include "task.h"
#include <algorithm>

namespace host_usb {
    namespace detail = host_comm::detail;
    static detail::fifo queue;
    static detail::stream parser;
    static TickType_t last_rx{};
    static bool initialized{}, gap{}, preparing_tx{};
    // BSP 借用此缓冲区，直到 IN 传输完成。
    alignas(4) static detail::frame tx;

    static void input(const std::uint8_t* data, std::size_t size) {
        static_assert(BSP_USB_WINUSB_REQUEST_SIZE <= queue.data.size());
        detail::critical lock;
        last_rx = xTaskGetTickCountFromISR();
        detail::count(&host_comm::counters::rx_bytes, size);
        if (size > queue.data.size() - queue.used) {
            queue.used = 0;
            gap = true;
            detail::count(&host_comm::counters::overflow);
        }
        queue.push({data, size});
    }

    bool init() {
        detail::critical lock;
        if (!initialized)
            initialized = bsp_usb_winusb_set_callback(input) == BSP_STATUS_OK;
        return initialized;
    }

    void process_rx() {
        std::size_t budget;
        {
            detail::critical lock;
            if (!initialized) return;
            if (!bsp_usb_is_configured()) {
                queue.used = parser.used = 0;
                return;
            }
            budget = queue.used;
        }
        std::uint8_t chunk[128];
        for (;;) {
            std::size_t size;
            bool expired;
            {
                detail::critical lock;
                if (gap) {
                    parser.used = 0;
                    gap = false;
                }
                size = std::min({budget, queue.used, sizeof(chunk)});
                if (size) queue.pop({chunk, size});
                expired = !size && !queue.used && parser.used &&
                    xTaskGetTickCount() - last_rx >= pdMS_TO_TICKS(50);
            }
            if (!size) {
                if (expired) parser.scan(true);
                return;
            }
            parser.input({chunk, size});
            budget -= size;
        }
    }

    bool send_raw(std::uint16_t id, host_comm::bytes payload) {
        static_assert(host_comm::max_frame <= BSP_USB_WINUSB_RESPONSE_SIZE);
        {
            detail::critical lock;
            if (!initialized || preparing_tx || bsp_usb_winusb_tx_busy()) {
                detail::count(&host_comm::counters::tx_failed);
                return false;
            }
            preparing_tx = true;
        }
        const auto size = detail::encode(id, payload, tx);
        const bool sent = size && bsp_usb_winusb_send(tx.data(), size) == BSP_STATUS_OK;
        detail::critical lock;
        preparing_tx = false;
        if (!sent) detail::count(&host_comm::counters::tx_failed);
        return sent;
    }
}
