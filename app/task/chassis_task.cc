//
// Created by Interweave on 2026/11/3.
//

#include "utils/os.h"
#include "bsp/time.h"
#include "motor/dji.h"

#include "app_config.hpp"
#include "motor/dm.h"

using motor::dji;
using motor::dm;

static dji front_left_drive("fl_drive", dji::M3508, {0x01, E_CAN_1, dji::CURRENT});
static dji rear_left_drive("rl_drive", dji::M3508, {0x02, E_CAN_1, dji::CURRENT});
static dji rear_right_drive("rr_drive", dji::M3508, {0x03, E_CAN_1, dji::CURRENT});
static dji front_right_drive("fr_drive", dji::M3508, {0x04, E_CAN_1, dji::CURRENT});

static dji front_left_steer("fl_steer", dji::GM6020, {0x01, E_CAN_2, dji::CURRENT});
static dji rear_left_steer("rl_steer", dji::GM6020, {0x02, E_CAN_2, dji::CURRENT});
static dji rear_right_steer("rr_steer", dji::GM6020, {0x03, E_CAN_2, dji::CURRENT});
static dji front_right_steer("fr_steer", dji::GM6020, {0x04, E_CAN_2, dji::CURRENT});

static void chassis_init() {
    front_left_drive.init();
    rear_left_drive.init();
    rear_right_drive.init();
    front_right_drive.init();

    front_left_steer.init();
    rear_left_steer.init();
    rear_right_steer.init();
    front_right_steer.init();
}

[[noreturn]] void chassis_task(void* args) {
    auto& mailbox = *static_cast<os::queue<app::WheelFeedback>*>(args);
    app::WheelFeedback wheel_feedback{};
    chassis_init();
    for (;;) {
        // 发送当前轮组状态
        wheel_feedback = {};
        wheel_feedback.timestamp = bsp_time_get_ms();
        mailbox.overwrite(wheel_feedback);

        os::task::sleep(1);
    }
}
