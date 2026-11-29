#include "power_meter/power_meter.h"

#include <limits>

#include "bsp/sys.h"
#include "bsp/time.h"

namespace power_meter {
    static constexpr float invalid = std::numeric_limits<float>::quiet_NaN();
    static data_t data_ = {invalid, invalid, invalid, 0, false};

    static float decode_value(const uint8_t *data) {
        const uint32_t raw = (static_cast<uint32_t>(data[0]) << 24) |
                             (static_cast<uint32_t>(data[1]) << 16) |
                             (static_cast<uint32_t>(data[2]) << 8) | data[3];
        if (raw == 0x80000000u) return invalid;
        return static_cast<int32_t>(raw) / 1000.0f;
    }

    static void callback(bsp_can_e, uint32_t, const uint8_t *data, size_t size) {
        if (data == nullptr || size != 8) return;
        const float voltage = decode_value(data);
        const float current = decode_value(data + 4);
        const data_t next = {voltage, current, voltage * current, bsp_time_get_ms(), true};

        const unsigned long state = bsp_sys_enter_critical();
        data_ = next;
        bsp_sys_exit_critical(state);
    }

    const data_t *data() {
        return &data_;
    }

    data_t state() {
        const unsigned long state = bsp_sys_enter_critical();
        const data_t copy = data_;
        bsp_sys_exit_critical(state);
        return copy;
    }

    void init(bsp_can_e port, uint32_t id) {
        BSP_ASSERT(bsp_can_set_callback(port, id, callback) == BSP_STATUS_OK);
    }
}
