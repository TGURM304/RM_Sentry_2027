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
#include "utils/vofa.h"
#include "rc/dr16.h"
#include "utils/msg.h"
#include "controller/pid.h"
#include <cmath>
#include "excitation.h"
#include <algorithm>
#include "filter/lowpass_filter.h"

#ifdef COMPILE_GIMBAL

using motor::dji;
using motor::dm;
static constexpr std::uint32_t MOTOR_TIMEOUT_MS = 100;
static msg::can_sender<app::GimbalToChassis, E_CAN_3, 0x036> chassis_sender;
static msg::can_receiver<app::ChassisToGimbal, E_CAN_3, 0x044> chassis_receiver;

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
                    .p_max = 3.1415926f,
                    .v_max = 30.0f,
                    .t_max = 10.0f
                });

static dm big_yaw("big_yaw", {
                      .slave_id = 0x06, .master_id = 0x05,
                      .port = E_CAN_3, .mode = dm::MIT,
                      .p_max = 3.1415926f,
                      .v_max = 30.0f,
                      .t_max = 10.0f
                  });

struct GimbalInput {
    std::uint32_t now{};
    rc::dr16::data_t rc{};
    ins::data_t imu;
    dji::feedback_t fric_left{}, fric_right{}, feeder{}, small_yaw{};
    dm::feedback_t pitch{}, big_yaw{};
    decltype(chassis_receiver.state()) chassis{};
};

enum class ControlSource {
    STOP,
    RC,
    HOST
};

struct GimbalTarget {
    float small_yaw_target_angle{}; // INS 连续航向角，rad
    float pitch_target_angle{}; // INS 俯仰角，rad
    float small_yaw_vel_ff{}; // rad/s
    float pitch_vel_ff_raw{}; // rad/s
    float big_yaw_target_angle{}; // 大 yaw 电机编码器角度，rad
    float big_yaw_vel_ff{}; // rad/s
    float fric_left_target_speed{}, fric_right_target_speed{}, feeder_target_speed{}; // rad/s
    float chassis_vx{}, chassis_vy{}; // 大 yaw 参考系，m/s
    float chassis_wz{}; // rad/s
};

static GimbalInput gimbal_input_update() {
    GimbalInput input;
    input.rc = rc::dr16::state();
    input.imu = ins::state();
    input.fric_left = fric_left.state();
    input.fric_right = fric_right.state();
    input.feeder = feeder.state();
    input.small_yaw = small_yaw.state();
    input.pitch = pitch.state();
    input.big_yaw = big_yaw.state();
    input.chassis = chassis_receiver.state();
    // 在采集后取时间，避免反馈时间戳晚于本轮判断时间。
    input.now = bsp_time_get_ms();
    return input;
}

static bool motor_feedback_fresh(std::uint32_t now, std::uint32_t timestamp) {
    return timestamp != 0 && now - timestamp <= MOTOR_TIMEOUT_MS;
}

static bool gimbal_motors_online(const GimbalInput& input) {
    for (const auto timestamp : {
             input.small_yaw.timestamp, input.pitch.timestamp, input.big_yaw.timestamp
         }) {
        if (!motor_feedback_fresh(input.now, timestamp)) return false;
    }
    return true;
}

static void send_gimbal_state(const GimbalInput& input) {
    static float continuous_yaw = 0.0f;
    const bool big_valid = motor_feedback_fresh(input.now, input.big_yaw.timestamp);
    const bool small_valid = motor_feedback_fresh(input.now, input.small_yaw.timestamp);
    const bool pitch_valid = motor_feedback_fresh(input.now, input.pitch.timestamp);
    if (big_valid) {
        continuous_yaw = app::unwrap_angle(input.big_yaw.pos - app::BIG_YAW_ZERO_RAD, continuous_yaw);
    } else {
        continuous_yaw = 0.0f;
    }

    // 无效关节填入非数值，避免把旧反馈当作新采样
    host_serial::send(host_packets::GimbalState{
        .timestamp = input.now,
        .big_yaw_relative_angle = big_valid ? continuous_yaw : NAN,
        .small_yaw_relative_angle = small_valid ? app::wrap_angle(input.small_yaw.angle - app::SMALL_YAW_ZERO_RAD) : NAN,
        .pitch_relative_angle = pitch_valid ? app::wrap_angle(input.pitch.pos - app::PITCH_ZERO_RAD) : NAN,
        .big_yaw_velocity = big_valid ? input.big_yaw.vel : NAN,
        .small_yaw_velocity = small_valid ? input.small_yaw.speed : NAN,
        .pitch_velocity = pitch_valid ? input.pitch.vel : NAN,
        .big_yaw_torque = big_valid ? input.big_yaw.torque : NAN,
        .small_yaw_torque = small_valid ? input.small_yaw.torque : NAN,
        .pitch_torque = pitch_valid ? input.pitch.torque : NAN,
    });
}

static bool shooter_motors_online(const GimbalInput& input) {
    for (const auto timestamp : {
             input.fric_left.timestamp, input.fric_right.timestamp, input.feeder.timestamp
         }) {
        if (timestamp == 0 || input.now - timestamp > MOTOR_TIMEOUT_MS) return false;
    }
    return true;
}

static void gimbal_stop() {
    fric_left.update(0.0f);
    fric_right.update(0.0f);
    feeder.update(0.0f);
    small_yaw.update(0.0f);
    pitch.control(0, 0, 0, 0, 0);
    big_yaw.control(0, 0, 0, 0, 0);
}

static controller::pid pitch_angle_pid;
static controller::pid pitch_speed_pid;

static controller::pid small_yaw_angle_pid;
static controller::pid small_yaw_speed_pid;

static controller::pid big_yaw_angle_pid;
static controller::pid big_yaw_speed_pid;

static controller::pid fric_left_speed_pid;
static controller::pid fric_right_speed_pid;
static controller::pid feeder_speed_pid;

static filter::low_pass_filter pitch_vel_ff_lpf;
static filter::low_pass_filter chassis_wz_ff_lpf;

static void gimbal_init() {
    fric_left.init();
    fric_right.init();
    feeder.init();
    small_yaw.init();
    pitch.init();
    big_yaw.init(); //电机初始化

    chassis_receiver.init();
    chassis_sender.init(); //通信初始化

    pitch_vel_ff_lpf.set_params(17.7f, 1000.0f);
    chassis_wz_ff_lpf.set_params(4.9f, 1000.0f);

    pitch_angle_pid.init({18.0, 0.0, 0.0, 0.0, 6.0});
    pitch_speed_pid.init({0.65f, 0.009f, 0.0f, 1.5f, 4.0f});
    small_yaw_angle_pid.init({20, 0, 0, 0, 18});
    small_yaw_speed_pid.init({4500, 55, 0, 6000, 16384});
    big_yaw_angle_pid.init({7.5, 0, 0, 0, 12});
    big_yaw_speed_pid.init({0.95, 0.0015, 0, 0.3, 8});
    fric_left_speed_pid.init({2200.0f, 1.2f, 0.0f, 1000.0f, 16384.0f});
    fric_right_speed_pid.init({2200.0f, 1.2f, 0.0f, 1000.0f, 16384.0f});
    feeder_speed_pid.init({800.0f, 3.5f, 0.0f, 5000.0f, 10000.0f}); //pid初始化

    pitch.reset();
    big_yaw.reset();

    os::task::sleep(100);

    pitch.enable();
    big_yaw.enable();
}

static void gimbal_control_reset(const GimbalInput& input, GimbalTarget& target) {
    target = {};
    target.small_yaw_target_angle = input.imu.yaw_total_angle;
    target.pitch_target_angle = input.imu.pitch;
    target.big_yaw_target_angle = input.big_yaw.pos;

    pitch_angle_pid.clear();
    pitch_speed_pid.clear();
    small_yaw_angle_pid.clear();
    small_yaw_speed_pid.clear();
    big_yaw_angle_pid.clear();
    big_yaw_speed_pid.clear();
    fric_left_speed_pid.clear();
    fric_right_speed_pid.clear();
    feeder_speed_pid.clear();
    pitch_vel_ff_lpf.clear();
    chassis_wz_ff_lpf.clear();
}

static void rc_target_update(const GimbalInput& input, GimbalTarget& target) {
    const auto& rc = input.rc;

    target.fric_left_target_speed = 0.0f; // rad/s
    target.fric_right_target_speed = 0.0f; // rad/s
    target.feeder_target_speed = 0.0f; // rad/s

    target.small_yaw_vel_ff = 0.0f; // 小 yaw 摇杆速度前馈，rad/s
    target.pitch_vel_ff_raw = 0.0f; // pitch 摇杆速度前馈，rad/s

    target.small_yaw_target_angle -= rc.rc_r[0] * 0.010f * 0.001;
    target.small_yaw_vel_ff = -rc.rc_r[0] * 0.010f;

    target.pitch_target_angle += rc.rc_r[1] * 0.0064f * 0.001;
    target.pitch_vel_ff_raw = rc.rc_r[1] * 0.0064f;
    //云台控制

    target.chassis_vx = rc.rc_l[1] / 660.0f * 2.;
    target.chassis_vy = -rc.rc_l[0] / 660.0f * 2; //速度控制，1m/s
    target.chassis_wz = -rc.reserved / 660.0f * 8;

    if (rc.s_r == 1) {
        target.fric_left_target_speed = -40.0f;
        target.fric_right_target_speed = 40.0f;
        target.feeder_target_speed = -6.0f;
        //发射机构控制
    }

    const float center_error = std::remainder(input.small_yaw.angle - app::SMALL_YAW_ZERO_RAD, 6.2831853f);
    target.big_yaw_target_angle = input.big_yaw.pos + center_error;

    const float chassis_wz = (input.chassis.timestamp && input.now - input.chassis.timestamp <= 100)
        ? input.chassis.data.wz
        : chassis_wz_ff_lpf.update(target.chassis_wz);
    target.big_yaw_vel_ff = 0.90f * target.small_yaw_vel_ff - 1.0f * chassis_wz;
}

static void gimbal_control_update(const GimbalInput& input, GimbalTarget& target) {
    const auto& imu = input.imu;
    const auto& big_yaw_feedback = input.big_yaw;

    float pitch_speed_feedforward = 0.0f; //速度前馈（总）
    float pitch_accel_feedforward = 0.0f; //加速度前馈（总）
    float pitch_gravity_feedforward = 0.0f; //重力前馈


    static std::uint32_t dm_enable_ms = 0;
    if (input.now - dm_enable_ms >= 50) {
        if (input.pitch.err == 0 || input.pitch.err == 0xD) {
            pitch.reset();
            pitch.enable();
        }
        if (input.big_yaw.err == 0 || input.big_yaw.err == 0xD) {
            big_yaw.reset();
            big_yaw.enable();
        }
        dm_enable_ms = input.now;
    }

    target.pitch_target_angle = std::clamp(target.pitch_target_angle, app::PITCH_MIN_RAD, app::PITCH_MAX_RAD);
    if (target.pitch_vel_ff_raw > 0.0f) {
        target.pitch_vel_ff_raw *= std::clamp((app::PITCH_MAX_RAD - target.pitch_target_angle) / app::PITCH_SOFT_ZONE_RAD, 0.0f, 1.0f);
    }
    else if (target.pitch_vel_ff_raw < 0.0f) {
        target.pitch_vel_ff_raw *= std::clamp((target.pitch_target_angle - app::PITCH_MIN_RAD) / app::PITCH_SOFT_ZONE_RAD, 0.0f, 1.0f);
    }

    pitch_speed_feedforward = pitch_vel_ff_lpf.update(0.92f * target.pitch_vel_ff_raw);

    float pitch_target_speed = std::clamp(
        pitch_angle_pid.update(imu.pitch, target.pitch_target_angle)
        + pitch_speed_feedforward,
        -6.0f, 6.0f
    );

    float pitch_output = pitch_speed_pid.update(imu.gyro[1], pitch_target_speed);

    pitch_gravity_feedforward = 1.085f * std::cos(imu.pitch) + 0.055f * std::sin(imu.pitch);

    pitch.control(
        0, 0, 0, 0,
        std::clamp(
            pitch_output + pitch_accel_feedforward + pitch_gravity_feedforward,
            -5.0f, 5.0f
        )
    );
    //pitch控制以及计算

    float small_yaw_target_speed = std::clamp(
        small_yaw_angle_pid.update(
            0.0f, std::remainder(target.small_yaw_target_angle - imu.yaw_total_angle, 6.2831853f)
        ) + target.small_yaw_vel_ff,
        -18.0f, 18.0f
    );

    float small_yaw_output = small_yaw_speed_pid.update(imu.gyro[2], small_yaw_target_speed);

    small_yaw.update(small_yaw_output);
    //小yaw控制以及计算

    float big_yaw_target_speed = std::clamp(
        big_yaw_angle_pid.update(
            0.0f,
            std::remainder(target.big_yaw_target_angle - big_yaw_feedback.pos, 6.2831853f)
        ) + target.big_yaw_vel_ff,
        -12.0f, 12.0f
    );

    float big_yaw_output = big_yaw_speed_pid.update(
        big_yaw_feedback.vel, big_yaw_target_speed
    );
    const float big_yaw_fric_ff =
        0.12f * std::tanh(big_yaw_target_speed / 0.8f) + 0.0055f * big_yaw_target_speed;
    
    big_yaw_output = std::clamp(big_yaw_output + big_yaw_fric_ff, -8.0f, 8.0f);

    big_yaw.control(0, 0, 0, 0, big_yaw_output);
    //大yaw控制计算

    static bool backing = false;
    static std::uint32_t jam_ms = 0, back_ms = 0;

        if (!shooter_motors_online(input)) {
            backing = false;
            jam_ms = 0;
            fric_left_speed_pid.clear();
            fric_right_speed_pid.clear();
            feeder_speed_pid.clear();
            fric_left.update(0.0f);
            fric_right.update(0.0f);
            feeder.update(0.0f);
        }
        else {
            // 1. 摩擦轮：防射反钳位 + 速度闭环 + 就绪判定
            const float fl_cmd = std::min(target.fric_left_target_speed, 0.0f);
            const float fr_cmd = std::max(target.fric_right_target_speed, 0.0f);
            fric_left.update(fric_left_speed_pid.update(input.fric_left.speed, fl_cmd));
            fric_right.update(fric_right_speed_pid.update(input.fric_right.speed, fr_cmd));

            const bool fric_ready = (fl_cmd <= -10.0f && fr_cmd >= 10.0f) &&
                                    (input.fric_left.speed <= fl_cmd + 3.0f) &&
                                    (input.fric_right.speed >= fr_cmd - 3.0f);

            // 2. 拨弹盘状态更新
            if (!fric_ready) {
                backing = false;
                jam_ms = 0;
            }
            else if (backing) {
                if (input.now - back_ms >= 300) {
                    backing = false;
                    jam_ms = 0;
                    feeder_speed_pid.clear();
                }
            }
            else if (target.feeder_target_speed < -0.5f &&
                     std::fabs(input.feeder.current) > 4.5f &&
                     std::fabs(input.feeder.speed) < 0.5f) {
                if (jam_ms == 0) jam_ms = input.now;
                if (input.now - jam_ms >= 300) {
                    backing = true;
                    back_ms = input.now;
                    feeder_speed_pid.clear();
                }
            }
            else {
                jam_ms = 0;
            }

            // 3. 拨弹盘统一输出
            if (backing) {
                feeder.update(2500.0f);
            }
            else {
                const float fd_cmd = fric_ready ? target.feeder_target_speed : 0.0f;
                feeder.update(feeder_speed_pid.update(input.feeder.speed, fd_cmd));
            }
        }

    //发射机构控制以及计算

    // vofa::send(
    //     E_UART_1,
    //     target.small_yaw_target_angle,            // i0：小 yaw 目标角度，rad
    //     imu.yaw_total_angle,               // i1：小 yaw 实际角度，rad
    //     small_yaw_target_speed,            // i2：小 yaw 目标角速度，rad/s
    //     imu.gyro[2],                       // i3：小 yaw 实际角速度，rad/s
    //     0.0f,                             // i4：追中目标偏角，rad
    //     std::remainder(
    //         input.small_yaw.angle - app::SMALL_YAW_ZERO_RAD,
    //         6.2831853f
    //     ),                                // i5：实际偏离中点的角度，rad
    //     big_yaw_target_speed,              // i6：大 yaw 目标角速度，rad/s
    //     big_yaw_feedback.vel,              // i7：大 yaw 实际角速度，rad/s
    //     target.chassis_wz                        // i8：底盘小陀螺目标角速度，rad/s
    // );
    //         vofa::send(
    //     E_UART_1,
    //     imu.roll  * 57.2957795f, // i0：roll，°
    //     imu.pitch * 57.2957795f, // i1：pitch，°
    //     imu.yaw   * 57.2957795f  // i2：yaw，°
    // );
    vofa::send(
        E_UART_1,
        target.pitch_target_angle * 57.2957795f, // i0：目标角度，°
        imu.pitch * 57.2957795f, // i1：INS 实际角度，°
        pitch_target_speed, // i2：目标角速度，rad/s
        imu.gyro[1], // i3：INS 实际角速度，rad/s
        pitch_output
        + pitch_accel_feedforward
        + pitch_gravity_feedforward, // i4：含前馈的力矩指令，N·m
        input.pitch.torque, // i5：电机回报力矩，N·m
        input.pitch.pos, // i6：电机编码器位置，rad
        input.pitch.timestamp // i7：最近电机反馈时间，ms
    );
}

[[noreturn]] void gimbal_task(void*) {
    BSP_ASSERT(host_serial::init(E_USB_CDC_0));

    gimbal_init();
    ControlSource source = ControlSource::STOP;
    bool source_initialized = false;
    bool motors_were_online = false;
    GimbalTarget target{};

    uint8_t cont = 0;
    std::uint8_t feedback_ticks = 0;
    TickType_t wake = xTaskGetTickCount();

    for (;;) {
        const auto input = gimbal_input_update();

        // 上位机通信
        host_serial::process_rx();
        const auto& imu = input.imu;
        host_packets::Imu packet{};
        for (unsigned i = 0; i < 3; ++i) {
            packet.accel[i] = imu.accel[i];
            packet.gyro[i] = imu.gyro[i];
        }
        for (unsigned i = 0; i < 4; ++i) packet.quaternion[i] = imu.q[i];
        host_serial::send(packet);
        // 云台任务周期为 1 ms，关节反馈按 200 Hz 独立分频
        if (++feedback_ticks == 5) {
            feedback_ticks = 0;
            send_gimbal_state(input);
        }

        const bool rc_online = input.rc.valid && input.now - input.rc.timestamp <= 100;
        const bool motors_online = gimbal_motors_online(input);

        ControlSource next_source;
        // 左拨杆：1 为 RC，0 为保持，-1 为导航。
        if (motors_online && rc_online && input.rc.s_l == 1) {
            next_source = ControlSource::RC;
        }
        else if (motors_online && rc_online && input.rc.s_l == -1) {
            next_source = ControlSource::HOST;
        }
        else {
            next_source = ControlSource::STOP;
        }

        const bool source_changed = !source_initialized || next_source != source ||
            motors_online != motors_were_online;
        if (source_changed) {
            gimbal_control_reset(input, target);
            source = next_source;
            source_initialized = true;
        }
        motors_were_online = motors_online;

        if (motors_online) {
            switch (source) {
            case ControlSource::RC:
                rc_target_update(input, target);
                break;
            case ControlSource::HOST:
                // TODO: 还没写呢
                break;
            case ControlSource::STOP:
                break;
            }
            gimbal_control_update(input, target);
        }
        else {
            gimbal_stop();
        }

        cont++;
        if (source_changed || cont >= 10) {
            cont = 0;
            *chassis_sender() = {
                .vx = target.chassis_vx,
                .vy = target.chassis_vy,
                .wz = target.chassis_wz,
                .relative_yaw = std::remainder(
                    app::BIG_YAW_ZERO_RAD - input.big_yaw.pos,
                    6.2831853f
                )
            };
            chassis_sender.send();
        }

        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1));
    }
}
#endif
