//
// Created by Interweave on 2026/11/3.
//

#include "utils/os.h"
#include "bsp/time.h"
#include "motor/dji.h"
#include "constnumber.h"
#include "app_config.hpp"
#include "motor/dm.h"
#include "utils/msg.h"
#include "controller/pid.h"
#include <cmath>
#include "ins/ins.h"
#include "utils/vofa.h"

using motor::dji;
using motor::dm;

struct ChassisCommand {
    float vx = 0.0f;           // 参考系向前速度，m/s
    float vy = 0.0f;           // 参考系向左速度，m/s
    float wz = 0.0f;           // 底盘逆时针角速度，rad/s
    float relative_yaw = 0.0f; // 底盘相对参考系的逆时针角，rad
};//云台到底盘

struct ChassisStatus {
    // 0：有电机未在线；1：八个底盘电机均在线。
    std::uint8_t motor_ready_flag = 0;
};//底盘到云台

static msg::can_receiver<ChassisCommand, E_CAN_3, 0x036> chassis_receiver;
static msg::can_sender<ChassisStatus, E_CAN_3, 0x044> chassis_sender;
static std::uint8_t motor_ready_flag = 0;

static void send_msg_to_gimbal() {
    *chassis_sender() = {
        .motor_ready_flag = motor_ready_flag
    };
    chassis_sender.send();
}//发送函数

static dji front_left_drive("fl_drive", dji::M3508, {0x01, E_CAN_1, dji::CURRENT}, 100);
static dji rear_left_drive("rl_drive", dji::M3508, {0x02, E_CAN_1, dji::CURRENT}, 100);
static dji rear_right_drive("rr_drive", dji::M3508, {0x03, E_CAN_1, dji::CURRENT}, 100);
static dji front_right_drive("fr_drive", dji::M3508, {0x04, E_CAN_1, dji::CURRENT}, 100);

static dji front_left_steer("fl_steer", dji::GM6020, {0x01, E_CAN_2, dji::CURRENT}, 100);
static dji rear_left_steer("rl_steer", dji::GM6020, {0x02, E_CAN_2, dji::CURRENT}, 100);
static dji rear_right_steer("rr_steer", dji::GM6020, {0x03, E_CAN_2, dji::CURRENT}, 100);
static dji front_right_steer("fr_steer", dji::GM6020, {0x04, E_CAN_2, dji::CURRENT}, 100);

struct WheelState {
    float encoder_angle; // 舵向编码器角，rad
    float motor_speed;   // 驱动电机反馈速度，rad/s
    float steer_angle;   // 零位及方向修正后的舵角，rad
    float wheel_speed;   // 方向修正后的轮速，rad/s
    float target_angle; // 目标舵角，rad
    float target_speed; // 目标轮轴角速度，rad/s
    float zero_angle = 0.0f;   // 舵向编码器零位，rad
};

// 顺序：左前、左后、右后、右前。
static WheelState wheel_state[4]{}; //轮组整体状态
static controller::pid drive_speed_pid[4]; // 驱动轮速度环
static controller::pid steer_angle_pid[4]; // 舵向角度外环
static controller::pid steer_speed_pid[4]; // 舵向速度内环
static float drive_current[4]{}; //轮电流原始值
static float steer_current[4]{}; //舵电流原始值

static inline void send_steer_vofa(float target_speed, float angle_error) {
    vofa::send(
        E_UART_1,
        front_left_steer.state().speed, // 速度环实际值，rad/s
        target_speed,                  // 速度环目标值，rad/s
        front_left_steer.output,        // 最终下发的原始电流指令
        angle_error,                   // 舵角误差，rad
        0.0f                           // 零误差参考
    );
}//6020调试

static inline void send_drive_vofa() {
    vofa::send(
        E_UART_1,
        wheel_state[0].wheel_speed,     // 速度环实际值，rad/s
        wheel_state[0].target_speed,    // 速度环目标值，rad/s
        front_left_drive.output        // 最终下发的原始电流指令
    );
}//3508调试

static void chassis_init() {
    front_left_drive.init();
    rear_left_drive.init();
    rear_right_drive.init();
    front_right_drive.init();

    front_left_steer.init();
    rear_left_steer.init();
    rear_right_steer.init();
    front_right_steer.init();

    chassis_receiver.init();
    chassis_sender.init();

    for (int i = 0; i < 4; ++i) {
        wheel_state[i].zero_angle = steer_zero[i];
        drive_speed_pid[i].init(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        steer_angle_pid[i].init(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        steer_speed_pid[i].init(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    }
} //初始化电机，通信，零点，pid

static void chassis_feedback_update(app::WheelFeedback& feedback) {
    // 左前、左后、右后、右前。
    feedback.steer_angle[0] = front_left_steer.state().angle;
    feedback.steer_angle[1] = rear_left_steer.state().angle;
    feedback.steer_angle[2] = rear_right_steer.state().angle;
    feedback.steer_angle[3] = front_right_steer.state().angle;

    feedback.drive_speed[0] = front_left_drive.state().speed;
    feedback.drive_speed[1] = rear_left_drive.state().speed;
    feedback.drive_speed[2] = rear_right_drive.state().speed;
    feedback.drive_speed[3] = front_right_drive.state().speed;

    for (int i = 0; i < 4; ++i) {
        feedback.steer_angle[i] =
            wrap_angle(feedback.steer_angle[i] - steer_zero[i]);

        feedback.drive_speed[i] *= drive_direction[i];
    }

    feedback.timestamp = bsp_time_get_ms();
}//更新轮组反馈

static void wheel_state_update(
    WheelState& wheel, float angle, float speed, float direction,
    float vx, float vy
) {
    wheel.encoder_angle = angle;
    wheel.motor_speed = speed;
    wheel.steer_angle = wrap_angle(wheel.encoder_angle - wheel.zero_angle);
    wheel.wheel_speed = direction * wheel.motor_speed;

    wheel.target_speed = sqrtf(vx * vx + vy * vy) / wheel_radius;

    if (vx == 0.0f && vy == 0.0f) {
        wheel.target_angle = wheel.steer_angle;
    } else {
        float angle_error = wrap_angle(atan2f(vy, vx) - wheel.steer_angle);

        if (angle_error > half_pi) {
            angle_error -= pi;
            wheel.target_speed = -wheel.target_speed;
        } else if (angle_error <= -half_pi) {
            angle_error += pi;
            wheel.target_speed = -wheel.target_speed;
        }

        wheel.target_angle = wrap_angle(wheel.steer_angle + angle_error);

        if (fabsf(angle_error) >= steer_cos_deadband) {
            const float cos_angle = fmaxf(0.0f, cosf(angle_error));
            wheel.target_speed *= cos_angle * cos_angle * cos_angle;
        }
    }
}//更新轮组状态

[[noreturn]] void chassis_task(void* args) {
    auto& mailbox = *static_cast<os::queue<app::WheelFeedback>*>(args);
    app::WheelFeedback wheel_feedback{};
    chassis_init();
    //uint32_t last_wake = bsp_time_get_ms();
    uint32_t last_check_time = bsp_time_get_ms();
    std::uint8_t cout = 0;
    float vx = 0.0f; // 向前为正，m/s
    float vy = 0.0f; // 向左为正，m/s
    float wz = 0.0f; // 俯视逆时针为正，rad/s
    for (;;) {
        // 更新并发送当前轮组状态
        chassis_feedback_update(wheel_feedback);
        mailbox.overwrite(wheel_feedback);
        os::task::sleep(1);

        if (bsp_time_get_ms() - last_check_time >= 100) {
            motor_ready_flag =
                bsp_time_get_ms() - front_left_drive.state().timestamp <= 100 &&
                bsp_time_get_ms() - rear_left_drive.state().timestamp <= 100 &&
                bsp_time_get_ms() - rear_right_drive.state().timestamp <= 100 &&
                bsp_time_get_ms() - front_right_drive.state().timestamp <= 100 &&
                bsp_time_get_ms() - front_left_steer.state().timestamp <= 100 &&
                bsp_time_get_ms() - rear_left_steer.state().timestamp <= 100 &&
                bsp_time_get_ms() - rear_right_steer.state().timestamp <= 100 &&
                bsp_time_get_ms() - front_right_steer.state().timestamp <= 100;

            last_check_time = bsp_time_get_ms();
        }
        const auto command = chassis_receiver.state();

        if (motor_ready_flag && command.timestamp != 0 &&
            bsp_time_get_ms() - command.timestamp <= 100) {
            // 实际角速度 rad/s × 补偿时间 s，得到角度补偿 rad。
            const float relative_yaw = command.data.relative_yaw +
                ins::state().gyro[2] * rotation_compensation_time;
            
            const float cos_yaw = cosf(relative_yaw);
            const float sin_yaw = sinf(relative_yaw);

            vx = cos_yaw * command.data.vx + sin_yaw * command.data.vy;
            vy = -sin_yaw * command.data.vx + cos_yaw * command.data.vy;
            wz = command.data.wz;
            } else {
                vx = vy = wz = 0.0f;
            }

        if (fabsf(vx) <= chassis_speed_deadband)
            vx = 0.0f;
        if (fabsf(vy) <= chassis_speed_deadband)
            vy = 0.0f;
        if (fabsf(wz) <= chassis_wz_deadband)
            wz = 0.0f;
        const float rotate = wz * wheel_offset / sqrt2;

        wheel_state_update(
            wheel_state[0],
            front_left_steer.state().angle, front_left_drive.state().speed,
            drive_direction[0], vx - rotate, vy + rotate
        );

        wheel_state_update(
            wheel_state[1],
            rear_left_steer.state().angle, rear_left_drive.state().speed,
            drive_direction[1], vx - rotate, vy - rotate
        );

        wheel_state_update(
            wheel_state[2],
            rear_right_steer.state().angle, rear_right_drive.state().speed,
            drive_direction[2], vx + rotate, vy - rotate
        );

        wheel_state_update(
            wheel_state[3],
            front_right_steer.state().angle, front_right_drive.state().speed,
            drive_direction[3], vx + rotate, vy + rotate
        );

        const float steer_speed[4] = {
            front_left_steer.state().speed,
            rear_left_steer.state().speed,
            rear_right_steer.state().speed,
            front_right_steer.state().speed
        };

        float target_steer_speed[4]{};
        float angle_error[4]{};

        for (int i = 0; i < 4; ++i) {
            drive_current[i] = drive_speed_pid[i].update(
                wheel_state[i].wheel_speed,
                wheel_state[i].target_speed
            ) * drive_direction[i];

            angle_error[i] = wrap_angle(
            wheel_state[i].target_angle - wheel_state[i].steer_angle);

            target_steer_speed[i] = steer_angle_pid[i].update(
                0.0f, angle_error[i]);

            steer_current[i] = steer_speed_pid[i].update(
                steer_speed[i], target_steer_speed[i]);
        }

        if (!motor_ready_flag || command.timestamp == 0 ||bsp_time_get_ms() - command.timestamp > 100)
            {
            for (int i = 0; i < 4; ++i) {
                drive_speed_pid[i].clear();
                steer_angle_pid[i].clear();
                steer_speed_pid[i].clear();
                drive_current[i] = steer_current[i] = 0.0f;
                target_steer_speed[i] = 0.0f;
            }
    }//检测电机在线超时，上版发送是否超时，不满足pid清空，输出,目标清零

        front_left_drive.update(drive_current[0]);
        rear_left_drive.update(drive_current[1]);
        rear_right_drive.update(drive_current[2]);
        front_right_drive.update(drive_current[3]);

        front_left_steer.update(steer_current[0]);
        rear_left_steer.update(steer_current[1]);
        rear_right_steer.update(steer_current[2]);
        front_right_steer.update(steer_current[3]);

        cout++;
        if (cout >= 10) {
            cout = 0;
            send_msg_to_gimbal();
        }
        send_steer_vofa(target_steer_speed[0], angle_error[0]);
        // send_drive_vofa();
    }
}
