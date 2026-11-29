//
// Created by Interweave on 2026/11/22.
//
#include "utils/os.h"
#include "host_serial.hpp"
#include "host_packets.hpp"
#include "ins/ins.h"

#include "app_config.hpp"
#include <cstdint>
#include "bsp/time.h"
#include "motor/dji.h"
#include "motor/dm.h"
#include "utils/os.h"
#include "utils/vofa.h"
#include "rc/dr16.h"
#include "app_msg_def.h"
#include "utils/msg.h"
#include "ins/ins.h"
#include "controller/pid.h"
#include <cmath>
#include "excitation.h"
#include <algorithm>
#ifdef COMPILE_GIMBAL


using motor::dji;
using motor::dm;
static msg::can_sender<ChassisCommand, E_CAN_3, 0x036> chassis_sender;
static msg::can_receiver<ChassisStatus, E_CAN_3, 0x044> chassis_receiver;

static dji fric_left("fric_left", dji::M3508,
                     {0x03, E_CAN_1, dji::CURRENT}, 100);

static dji fric_right("fric_right", dji::M3508,
                      {0x02, E_CAN_1, dji::CURRENT}, 100);

static dji feeder("feeder", dji::M2006,
                  {0x01, E_CAN_1, dji::CURRENT}, 100);

static dji small_yaw("small_yaw", dji::GM6020,
                     {0x02, E_CAN_1, dji::CURRENT}, 100);

static dm pitch("pitch", {
    .slave_id = 0x04, .master_id = 0x14,
    .port = E_CAN_2, .mode = dm::MIT,
    .p_max = 12.5f,
    .v_max = 30.0f,
    .t_max = 10.0f
});

static dm big_yaw("big_yaw", {
    .slave_id = 0x06, .master_id = 0x05,
    .port = E_CAN_3, .mode = dm::MIT,
    .p_max = 12.5f,
    .v_max = 30.0f,
    .t_max = 10.0f
});

static controller::pid pitch_angle_pid;
static controller::pid pitch_speed_pid;

static controller::pid small_yaw_angle_pid;
static controller::pid small_yaw_speed_pid;

static controller::pid big_yaw_angle_pid;
static controller::pid big_yaw_speed_pid;

static controller::pid fric_left_speed_pid;
static controller::pid fric_right_speed_pid;
static controller::pid feeder_speed_pid;

static void gimbal_init() {
    fric_left.init();
    fric_right.init();
    feeder.init();
    small_yaw.init();
    pitch.init();
    big_yaw.init(); //电机初始化

    chassis_receiver.init();
    chassis_sender.init();  //通信初始化

    pitch_angle_pid.init({});
    pitch_speed_pid.init({});
    small_yaw_angle_pid.init({});
    small_yaw_speed_pid.init({});
    big_yaw_angle_pid.init({});
    big_yaw_speed_pid.init({});
    fric_left_speed_pid.init({});
    fric_right_speed_pid.init({});
    feeder_speed_pid.init({});  //pid初始化

    pitch.reset();
    big_yaw.reset();

    os::task::sleep(100);

    pitch.enable();
    big_yaw.enable();
}

[[noreturn]] void gimbal_task(void*) {
    gimbal_init();
    auto imu = ins::state();

    float small_yaw_target_angle = imu.yaw_total_angle;
    float pitch_target_angle = imu.pitch;
    float big_yaw_target_angle = big_yaw.state().pos;

    // 前馈预留，暂不参与计算。
    float pitch_speed_feedforward = 0.0f;
    float pitch_accel_feedforward = 0.0f;
    float pitch_gravity_feedforward = 0.0f; //控制单位尽量采用力矩，pitch轴前馈

    uint8_t cont = 0;

    [[maybe_unused]] yaw_sweep_t big_yaw_sweep = {
        .state = {},
        .amplitude_low = 0.0f, // N·m，低于 5 Hz
        .amplitude = 0.0f      // N·m，5 Hz 及以上
    };

    [[maybe_unused]] yaw_sweep_t small_yaw_sweep = {
        .state = {},
        .amplitude_low = 0.0f, // 原始电流控制值，低于 5 Hz
        .amplitude = 0.0f      // 原始电流控制值，5 Hz 及以上
    };

    [[maybe_unused]] pitch_sweep_t pitch_sweep_data = {
        .state = {},
        .amplitude = 0.0f      // rad
    };

    [[maybe_unused]] const float pitch_sweep_center = pitch_target_angle;
    //扫频测试使用



[[noreturn]] void gimbal_task(void* args) {
    BSP_ASSERT(host_serial::init(E_USB_CDC_0));
    auto wake = xTaskGetTickCount();
    for (;;) {
        // 上位机通信
        host_serial::process_rx();
        const auto data = ins::state();
        host_packets::Imu packet{};
        for (unsigned i = 0; i < 3; ++i) {
            packet.raw_accel[i] = data.raw.accel[i];
            packet.raw_gyro[i] = data.raw.gyro[i];
            packet.accel[i] = data.accel[i];
            packet.gyro[i] = data.gyro[i];
        }
        packet.temperature = data.raw.temp;
        for (unsigned i = 0; i < 4; ++i) packet.quaternion[i] = data.q[i];
        packet.roll = data.roll;
        packet.pitch = data.pitch;
        packet.yaw = data.yaw;
        packet.yaw_total_angle = data.yaw_total_angle;
        host_serial::send(packet);
        const auto remote = rc::dr16::state();
        const auto big_yaw_feedback = big_yaw.state();
        imu = ins::state();

        [[maybe_unused]] float test_yaw_speed = 0.0f;   // rad/s
        [[maybe_unused]] float test_pitch_speed = 0.0f; // rad/s

        float chassis_vx = 0.0f;
        float chassis_vy = 0.0f;
        float chassis_wz = 0.0f;

        float fric_left_target_speed = 0.0f;  // rad/s
        float fric_right_target_speed = 0.0f; // rad/s
        float feeder_target_speed = 0.0f;     // rad/s

        if (remote.s_r == 0 && remote.timestamp != 0 &&
                    bsp_time_get_ms() - remote.timestamp <= 100)
            {

            small_yaw_target_angle -= remote.rc_r[0] * 0.013f * 0.001;
            pitch_target_angle += remote.rc_r[1] * 0.0044f * 0.001;//云台控制

            // 速度测试：沿用现有摇杆方向和灵敏度，不积分为角度。
            test_yaw_speed = -remote.rc_r[0] * 0.013f;
            test_pitch_speed = remote.rc_r[1] * 0.0044f;

            chassis_vx = remote.rc_l[1] / 660.0f;
            chassis_vy = -remote.rc_l[0] / 660.0f;//速度控制，1m/s
            chassis_wz = -remote.reserved / 660.0f;

            if (remote.s_l == 1) {
                fric_left_target_speed = 33.0f;
                fric_right_target_speed = -33.0f;
                feeder_target_speed = -4.0f;
            }
            }

        float pitch_target_speed = pitch_angle_pid.update(
           imu.pitch,
           pitch_target_angle
           // pitch_sweep_center + pitch_sweep(&pitch_sweep_data)
       ) + pitch_speed_feedforward;

        // pitch 遥控速度测试：取消下一行注释，覆盖角度环给出的速度目标。
        // pitch_target_speed = test_pitch_speed;

        // vofa部分
        // vofa::send(E_UART_1, packet.roll, packet.pitch, packet.yaw, packet.yaw_total_angle);



        float pitch_output = pitch_speed_pid.update(imu.gyro[1], pitch_target_speed);

        pitch.control(
            0, 0, 0, 0,
            pitch_output
                + pitch_accel_feedforward
                + pitch_gravity_feedforward
        );
        //pitch控制以及计算

        float small_yaw_target_speed = small_yaw_angle_pid.update(
           0.0f, std::remainder(small_yaw_target_angle - imu.yaw_total_angle, 6.2831853f)
       );

        // 小 yaw 遥控速度测试。
        // small_yaw_target_speed = test_yaw_speed;

        float small_yaw_output = small_yaw_speed_pid.update(imu.gyro[2], small_yaw_target_speed);

        // 小 yaw 电流扫频：测试时取消下一行注释，临时覆盖 PID 输出。
        // small_yaw_output = gm6020_sweep(&small_yaw_sweep);

        small_yaw.update(small_yaw_output);
        //小yaw控制以及计算

        float big_yaw_target_speed = big_yaw_angle_pid.update(
           0.0f, std::remainder(big_yaw_target_angle - big_yaw_feedback.pos, 6.2831853f)
       );

        // 大 yaw 遥控速度测试。
        // big_yaw_target_speed = test_yaw_speed;

        float big_yaw_output = big_yaw_speed_pid.update(big_yaw_feedback.vel, big_yaw_target_speed);

        // 大 yaw 力矩扫频：测试时取消下一行注释，临时覆盖 PID 输出。
        // big_yaw_output = dm4310_sweep(&big_yaw_sweep);

        big_yaw.control(0, 0, 0, 0, big_yaw_output);
        //大yaw控制以及计算

        fric_left.update(
            fric_left_speed_pid.update(fric_left.state().speed, fric_left_target_speed)
        );
        fric_right.update(
            fric_right_speed_pid.update(fric_right.state().speed, fric_right_target_speed)
        );
        feeder.update(
            feeder_speed_pid.update(feeder.state().speed, feeder_target_speed)
        );
        //发射机构控制以及计算

        cont++;

        if (cont >= 10) {
            cont = 0;
            *chassis_sender() = {
                .vx = chassis_vx,
                .vy = chassis_vy,
                .wz = chassis_wz,
                .relative_yaw = 0.0f
            };
            chassis_sender.send();
        }

        if (cont % 2 == 0) {
            vofa::send(
                E_UART_1,
                big_yaw_feedback.pos,
                small_yaw.state().angle,
                pitch.state().pos,
                imu.pitch
            );
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1));
        os::task::sleep(1);
    }
}
#endif