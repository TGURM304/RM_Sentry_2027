#pragma once

#include "bsp/can.h"

namespace power_meter {
    typedef struct {
        // V、A、W；无效读数为 NaN。
        float voltage, current, power;
        uint32_t timestamp;  // 最近一帧的接收时间，单位 ms
        bool received;
    } data_t;

    // 指向中断更新的数据；任务读取整帧时使用 state()。
    const data_t *data();
    data_t state();
    void init(bsp_can_e port, uint32_t id = 0x300);
}
