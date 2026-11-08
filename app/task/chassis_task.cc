//
// Created by Interweave on 2026/11/3.
//

#include "utils/os.h"
#include "bsp/time.h"
#include "motor/dji.h"
#include "constnumber.h"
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

struct WheelState {
    float encoder_angle; // 舵向编码器角，rad
    float motor_speed;   // 驱动电机反馈速度，rad/s
    float steer_angle;   // 零位及方向修正后的舵角，rad
    float wheel_speed;   // 方向修正后的轮速，rad/s
    float target_angle; // 目标舵角，rad
    float target_speed; // 目标轮轴角速度，rad/s
};

// 顺序：左前、左后、右后、右前。
static WheelState wheel_state[4]{};

static void chassis_init() {
    front_left_drive.init();
    rear_left_drive.init();
    rear_right_drive.init();
    front_right_drive.init();

    front_left_steer.init();
    rear_left_steer.init();
    rear_right_steer.init();
    front_right_steer.init();
} //初始化电机

static void chassis_feedback_update(app::WheelFeedback& feedback) {
    // 左前、左后、右后、右前，单位 rad。
    feedback.steer_angle[0] = front_left_steer.state().angle;
    feedback.steer_angle[1] = rear_left_steer.state().angle;
    feedback.steer_angle[2] = rear_right_steer.state().angle;
    feedback.steer_angle[3] = front_right_steer.state().angle;

    // 减速箱输出轴角速度，单位 rad/s。
    feedback.drive_speed[0] = front_left_drive.state().speed;
    feedback.drive_speed[1] = rear_left_drive.state().speed;
    feedback.drive_speed[2] = rear_right_drive.state().speed;
    feedback.drive_speed[3] = front_right_drive.state().speed;

    feedback.timestamp = bsp_time_get_ms();
} //更新轮组反馈

static void wheel_state_update() {
    wheel_state[0].encoder_angle = front_left_steer.state().angle;
    wheel_state[1].encoder_angle = rear_left_steer.state().angle;
    wheel_state[2].encoder_angle = rear_right_steer.state().angle;
    wheel_state[3].encoder_angle = front_right_steer.state().angle;

    wheel_state[0].motor_speed = front_left_drive.state().speed;
    wheel_state[1].motor_speed = rear_left_drive.state().speed;
    wheel_state[2].motor_speed = rear_right_drive.state().speed;
    wheel_state[3].motor_speed = front_right_drive.state().speed;

    for (int i = 0; i < 4; ++i) {
        wheel_state[i].steer_angle = wrap_angle(
            wheel_state[i].encoder_angle - steer_zero[i]
        );

        wheel_state[i].wheel_speed =
            drive_direction[i] * wheel_state[i].motor_speed;
    }
} //更新轮组状态

[[noreturn]] void chassis_task(void* args) {
    auto& mailbox = *static_cast<os::queue<app::WheelFeedback>*>(args);
    app::WheelFeedback wheel_feedback{};
    chassis_init();
    uint32_t last_wake = bsp_time_get_ms();
    float vx = 0.0f; // 向前为正，m/s
    float vy = 0.0f; // 向左为正，m/s
    float wz = 0.0f; // 俯视逆时针为正，rad/s
    for (;;) {
        // 更新并发送当前轮组状态
        chassis_feedback_update(wheel_feedback);
        mailbox.overwrite(wheel_feedback);
        os::task::sleep(1);
        //更新内部轮组状态
        wheel_state_update();
    }
}
