#include "utils/os.h"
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
#include <algorithm>
#ifdef COMPILE_GIMBAL


using motor::dji;
using motor::dm;
static msg::can_sender<ChassisCommand, E_CAN_3, 0x036> chassis_sender;
static msg::can_receiver<ChassisStatus, E_CAN_3, 0x044> chassis_receiver;

static dji fric_left("fric_left", dji::M3508,
                     {0x01, E_CAN_1, dji::CURRENT},100);

static dji fric_right("fric_right", dji::M3508,
                      {0x02, E_CAN_1, dji::CURRENT},100);

static dji feeder("feeder", dji::M2006,
                  {0x03, E_CAN_1, dji::CURRENT},100);

static dji small_yaw("small_yaw", dji::GM6020,
                     {0x01, E_CAN_1, dji::CURRENT},100);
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

    float fric_left_target_speed = 0.0f;  // rad/s
    float fric_right_target_speed = 0.0f; // rad/s
    float feeder_target_speed = 0.0f;     // rad/s

    // 前馈预留，暂不参与计算。
    float pitch_speed_feedforward = 0.0f;
    float pitch_accel_feedforward = 0.0f;
    float pitch_gravity_feedforward = 0.0f; //控制单位尽量采用力矩，pitch轴前馈

    uint8_t cont = 0;
    for (;;) {
        const auto remote = rc::dr16::state();
        const auto big_yaw_feedback = big_yaw.state();
        imu = ins::state();

        float chassis_vx = 0.0f;
        float chassis_vy = 0.0f;
        float chassis_wz = 0.0f;

        if (remote.s_r == 0 && remote.timestamp != 0 &&
                    bsp_time_get_ms() - remote.timestamp <= 100)
            {

            small_yaw_target_angle -= remote.rc_r[0] * 0.013f * 0.001;
            pitch_target_angle += remote.rc_r[1] * 0.0044f * 0.001;//云台控制

            chassis_vx = remote.rc_l[1] / 660.0f;
            chassis_vy = -remote.rc_l[0] / 660.0f;//速度控制，1m/s

            chassis_wz = -remote.reserved / 660.0f;
            }

        float pitch_target_speed =
           pitch_angle_pid.update(imu.pitch, pitch_target_angle)
           + pitch_speed_feedforward;

        float pitch_output = pitch_speed_pid.update(imu.gyro[1], pitch_target_speed);

        pitch.control(
            0, 0, 0, 0,
            pitch_output
                + pitch_accel_feedforward
                + pitch_gravity_feedforward
        );

        float small_yaw_target_speed = small_yaw_angle_pid.update(
           0.0f, std::remainder(small_yaw_target_angle - imu.yaw_total_angle, 6.2831853f)
       );
        float small_yaw_output = small_yaw_speed_pid.update(imu.gyro[2], small_yaw_target_speed);

        small_yaw.update(small_yaw_output);

        float big_yaw_target_speed = big_yaw_angle_pid.update(
           0.0f, std::remainder(big_yaw_target_angle - big_yaw_feedback.pos, 6.2831853f)
       );
        float big_yaw_output = big_yaw_speed_pid.update(big_yaw_feedback.vel, big_yaw_target_speed);

        big_yaw.control(0, 0, 0, 0, big_yaw_output);

        fric_left.update(
            fric_left_speed_pid.update(fric_left.state().speed, fric_left_target_speed)
        );
        fric_right.update(
            fric_right_speed_pid.update(fric_right.state().speed, fric_right_target_speed)
        );
        feeder.update(
            feeder_speed_pid.update(feeder.state().speed, feeder_target_speed)
        );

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
        if (++cont >= 2) {
            cont = 0;

            vofa::send(
                E_UART_1,
                remote.rc_l[0]
            );
        }

        os::task::sleep(1);
    }
}
#endif