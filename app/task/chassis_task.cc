//
// Created by Interweave on 2026/11/3.
//
#include "app_config.hpp"
#include "utils/os.h"
#include "bsp/time.h"
#include "motor/dji.h"
#include "motor/dm.h"
#include "utils/msg.h"
#include "controller/pid.h"
#include <cmath>
#include "ins/ins.h"
#include "utils/vofa.h"
#include "excitation.h"
#ifdef COMPILE_CHASSIS
using motor::dji;
using motor::dm;

static msg::can_receiver<app::ChassisCommand, E_CAN_3, 0x036> chassis_receiver;
static msg::can_sender<app::ChassisStatus, E_CAN_3, 0x044> chassis_sender;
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
static constexpr float steer_speed_ff = 250.0f;//速度前馈（舵pid）系数
constexpr float kDriveDampingFF = 60.0f; //阻尼（速度）前馈，（轮pid）系数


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
        wheel_state[i].zero_angle = app::steer_zero[i];
        drive_speed_pid[i].init(650.0f, 2.5f, 0.0f, 2000.0f, 16384.0f);
        steer_angle_pid[i].init(20.0f, 0.0f, 0.0f, 5.0f, 16.0);
        steer_speed_pid[i].init(900.0f, 10.0f, 0.0f, 10000.0f, 16384.0f);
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
        app::wrap_angle(app::steer_zero[i] - feedback.steer_angle[i]);

        feedback.drive_speed[i] *= app::drive_direction[i];
    }

    feedback.timestamp = bsp_time_get_ms();
}//更新轮组反馈

static void wheel_state_update(
    WheelState& wheel, float angle, float speed, float direction,
    float vx, float vy
) {
    wheel.encoder_angle = angle;
    wheel.motor_speed = speed;
    wheel.steer_angle = app::wrap_angle(wheel.zero_angle - wheel.encoder_angle);
    wheel.wheel_speed = direction * wheel.motor_speed;

    wheel.target_speed = sqrtf(vx * vx + vy * vy) / app::wheel_radius;

    if (vx == 0.0f && vy == 0.0f) {
        wheel.target_angle = wheel.steer_angle;
    } else {
        float angle_error = app::wrap_angle(atan2f(vy, vx) - wheel.steer_angle);

        if (angle_error > app::half_pi) {
            angle_error -= app::pi;
            wheel.target_speed = -wheel.target_speed;
        } else if (angle_error <= -app::half_pi) {
            angle_error += app::pi;
            wheel.target_speed = -wheel.target_speed;
        }

        wheel.target_angle = app::wrap_angle(wheel.steer_angle + angle_error);

        if (fabsf(angle_error) >= app::steer_cos_deadband) {
            const float cos_angle = fmaxf(0.0f, cosf(angle_error));
            wheel.target_speed *= cos_angle * cos_angle * cos_angle;
        }
    }
}//更新轮组状态

[[noreturn]] void chassis_task(void* args) {
    auto& mailbox = *static_cast<os::queue<app::WheelFeedback>*>(args);
    app::WheelFeedback wheel_feedback{};
    chassis_init();

    uint32_t last_check_time = bsp_time_get_ms();
    std::uint8_t cout = 0;
    float vx = 0.0f; // 向前为正，m/s
    float vy = 0.0f; // 向左为正，m/s
    float wz = 0.0f; // 俯视逆时针为正，rad/s

    for (;;) {
        chassis_feedback_update(wheel_feedback);        // 更新反馈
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
        const auto* command = chassis_receiver();

        if (motor_ready_flag && chassis_receiver.timestamp != 0 &&
            bsp_time_get_ms() - chassis_receiver.timestamp <= 100) {
            // 实际角速度 rad/s × 补偿时间 s，得到角度补偿 rad。
            const float relative_yaw = 	command->relative_yaw +
                ins::state().gyro[2] * app::rotation_compensation_time;
            
            const float cos_yaw = cosf(relative_yaw);
            const float sin_yaw = sinf(relative_yaw);

            vx = cos_yaw * 	command->vx + sin_yaw * command->vy;
            vy = -sin_yaw * command->vx + cos_yaw * command->vy;
            wz = command->wz;
            } else {
                vx = vy = wz = 0.0f;
            }

        if (fabsf(vx) <= app::chassis_speed_deadband)
            vx = 0.0f;
        if (fabsf(vy) <= app::chassis_speed_deadband)
            vy = 0.0f;
        if (fabsf(wz) <= app::chassis_wz_deadband)
            wz = 0.0f;
        const float rotate = wz * app::wheel_offset / app::sqrt2;

        wheel_state_update(
            wheel_state[0],
            front_left_steer.state().angle, front_left_drive.state().speed,
            app::drive_direction[0], vx - rotate, vy + rotate
        );

        wheel_state_update(
            wheel_state[1],
            rear_left_steer.state().angle, rear_left_drive.state().speed,
            app::drive_direction[1], vx - rotate, vy - rotate
        );

        wheel_state_update(
            wheel_state[2],
            rear_right_steer.state().angle, rear_right_drive.state().speed,
            app::drive_direction[2], vx + rotate, vy - rotate
        );

        wheel_state_update(
            wheel_state[3],
            front_right_steer.state().angle, front_right_drive.state().speed,
            app::drive_direction[3], vx + rotate, vy + rotate
        );

        constexpr float kMaxWheelSpeed = 45.0f; // rad/s，(进一步限幅)
        float max_target_speed = 0.0f;
        for (int i = 0; i < 4; ++i) {
            max_target_speed = fmaxf(max_target_speed, fabsf(wheel_state[i].target_speed));
        }
        if (max_target_speed > kMaxWheelSpeed) {
            const float scale = kMaxWheelSpeed / max_target_speed;
            for (int i = 0; i < 4; ++i) {
                wheel_state[i].target_speed *= scale;
            }
        }

        const float steer_speed[4] = {
            front_left_steer.state().speed,
            rear_left_steer.state().speed,
            rear_right_steer.state().speed,
            front_right_steer.state().speed
        };

        float target_steer_speed[4]{};
        float angle_error[4]{};

        for (int i = 0; i < 4; ++i) {

            drive_current[i] = std::clamp(
                drive_speed_pid[i].update(
                    wheel_state[i].wheel_speed,
                    wheel_state[i].target_speed
                ) + kDriveDampingFF * wheel_state[i].target_speed,
                -16384.0f, 16384.0f
            ) * app::drive_direction[i];

            angle_error[i] = app::wrap_angle(
            wheel_state[i].target_angle - wheel_state[i].steer_angle);

            target_steer_speed[i] = -steer_angle_pid[i].update(
                0.0f, angle_error[i]
            );

            steer_current[i] = std::clamp(
              steer_speed_pid[i].update(steer_speed[i],target_steer_speed[i])
             + std::clamp(steer_speed_ff * target_steer_speed[i],-1500.0f,1500.0f),-16384.0f,16384.0f);
        }

        if (!motor_ready_flag || chassis_receiver.timestamp == 0 ||bsp_time_get_ms() - chassis_receiver.timestamp > 100)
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

        vofa::send(
    E_UART_1,
    wheel_state[0].target_speed, // i0：左前目标速度
    wheel_state[0].wheel_speed,  // i1：左前实际速度
    wheel_state[1].target_speed, // i2：左后目标速度
    wheel_state[1].wheel_speed,  // i3：左后实际速度
    wheel_state[2].target_speed, // i4：右后目标速度
    wheel_state[2].wheel_speed,  // i5：右后实际速度
    wheel_state[3].target_speed, // i6：右前目标速度
    wheel_state[3].wheel_speed ,  // i7：右前实际速度
    wheel_state[3].target_angle * 57.2957795f, // i8：四号舵轮目标角度，°
   wheel_state[3].steer_angle  * 57.2957795f  // i9：四号舵轮实际角度，°
);
    }
}
#endif
