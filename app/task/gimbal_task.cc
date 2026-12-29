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
    host_packets::GimbalCommand host_cmd{};
    std::uint32_t host_cmd_ms{};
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
    static host_packets::GimbalCommand last_host_cmd{};
    static std::uint32_t last_host_cmd_ms = 0;
    host_serial::process_rx();
    if (host_serial::receive(last_host_cmd)) {
        last_host_cmd_ms = bsp_time_get_ms();
    }
    input.host_cmd = last_host_cmd;
    input.host_cmd_ms = last_host_cmd_ms;
    // 在采集后取时间，避免反馈时间戳晚于本轮判断时间。
    input.now = bsp_time_get_ms();
    return input;
}

static bool gimbal_motors_online(const GimbalInput& input) {
    for (const auto timestamp : {
             input.small_yaw.timestamp, input.pitch.timestamp, input.big_yaw.timestamp
         }) {
        if (timestamp == 0 || input.now - timestamp > MOTOR_TIMEOUT_MS) return false;
    }
    return true;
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
    chassis_wz_ff_lpf.set_params(18.0f, 1000.0f);

    pitch_angle_pid.init({18.0, 0.0, 0.0, 0.0, 6.0});
    pitch_speed_pid.init({0.65f, 0.009f, 0.0f, 1.5f, 4.0f});
    small_yaw_angle_pid.init({20, 0, 0, 0, 18});
    small_yaw_speed_pid.init({4500, 55, 0, 6000, 16384});
    big_yaw_angle_pid.init({10, 0, 0, 0, 12});
    big_yaw_speed_pid.init({0.95, 0.004, 0, 1.5, 8});
    fric_left_speed_pid.init({2200,1.2,0,1000,16384});
    fric_right_speed_pid.init({2200,1.2,0,1000,16384});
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
        target.fric_left_target_speed = -33.0f;
        target.fric_right_target_speed = 33.0f;
        target.feeder_target_speed = -4.0f;
        //发射机构控制
    }

    const float center_error = std::remainder(input.small_yaw.angle - 3.15f, 6.2831853f);
    target.big_yaw_target_angle = input.big_yaw.pos + center_error;

    // 用副本预估本轮小 yaw 目标速度，避免重复推进闭环 PID 状态。
    auto angle_pid = small_yaw_angle_pid;
    const float small_yaw_target_speed = std::clamp(
        angle_pid.update(
            0.0f, std::remainder(target.small_yaw_target_angle - input.imu.yaw_total_angle, 6.2831853f)
        ) + target.small_yaw_vel_ff,
        -18.0f, 18.0f
    );
    const bool wz_ok = input.chassis.timestamp != 0 && input.now - input.chassis.timestamp <= 50;
    const float chassis_wz_ff_filt = chassis_wz_ff_lpf.update(wz_ok ? input.chassis.data.wz : target.chassis_wz);

    target.big_yaw_vel_ff =
        0.85f * small_yaw_target_speed // 大 yaw 跟随小 yaw 的速度前馈
        - 1.00f * chassis_wz_ff_filt;  // 小陀螺底盘反向前馈
}

static void gimbal_control_update(const GimbalInput& input, GimbalTarget& target) {
    const auto& imu = input.imu;
    const auto& big_yaw_feedback = input.big_yaw;

    float pitch_speed_feedforward = 0.0f; //速度前馈（总）
    float pitch_accel_feedforward = 0.0f; //加速度前馈（总）
    float pitch_gravity_feedforward = 0.0f; //重力前馈

    constexpr float kPitchMin = -0.35f; // -20.05°
    constexpr float kPitchMax = 0.37f; // +21.20°
    constexpr float kSoftZone = 0.08f; // 前馈衰减区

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
    //防止达妙掉线，每50ms检测进行使能

    target.pitch_target_angle = std::clamp(target.pitch_target_angle, kPitchMin, kPitchMax);
    if (target.pitch_vel_ff_raw > 0.0f) {
        target.pitch_vel_ff_raw *= std::clamp((kPitchMax - target.pitch_target_angle) / kSoftZone, 0.0f, 1.0f);
    }
    else if (target.pitch_vel_ff_raw < 0.0f) {
        target.pitch_vel_ff_raw *= std::clamp((target.pitch_target_angle - kPitchMin) / kSoftZone, 0.0f, 1.0f);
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
        0.24f * std::tanh(big_yaw_target_speed / 0.4f) + 0.0055f * big_yaw_target_speed;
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

    vofa::send(
         E_UART_1,
         target.fric_left_target_speed,   // i0：左摩擦轮目标速度，rad/s（折算减速比后）
         input.fric_left.speed,           // i1：左摩擦轮实际速度，rad/s
         target.fric_right_target_speed,  // i2：右摩擦轮目标速度，rad/s
         input.fric_right.speed,          // i3：右摩擦轮实际速度，rad/s
         target.feeder_target_speed,      // i4：拨弹盘目标速度，rad/s（折算 36:1 后）
         input.feeder.speed,           // i5：拨弹盘实际速度，rad/s
         fric_left.feedback.current,
         fric_right.feedback.current
     );
    // vofa::send(
    //     E_UART_1,
    //     target.pitch_target_angle * 57.2957795f,                                              // i0：目标角度，°
    //     imu.pitch * 57.2957795f,                                                              // i1：INS 实际角度，°
    //     pitch_target_speed,                                                                   // i2：目标角速度，rad/s
    //     imu.gyro[1],                                                                          // i3：INS 实际角速度，rad/s
    //     pitch_output,                                                                         // i4：纯 PID 力矩输出，N·m
    //     pitch_gravity_feedforward,                                                            // i5：当前重力前馈，N·m
    //     std::clamp(pitch_output + pitch_accel_feedforward + pitch_gravity_feedforward, -5.0f, 5.0f), // i6：总力矩指令，N·m
    //     input.pitch.torque,                                                                   // i7：电机回报实测力矩，N·m
    //     input.pitch.vel                                                                       // i8：电机回报角速度，rad/s
    // );
}

static void big_yaw_follow_update(const GimbalInput& input, GimbalTarget& target) {
    const float center_error = std::remainder(input.small_yaw.angle - 3.15f, app::TWO_PI);
    // 平滑软死区：小误差(±10°内)柔化增益防乱晃，大误差(>20°)平滑拉满全速追中
    const float soft_gain = 0.25f + 0.75f * std::tanh(std::fabs(center_error) / 0.26f);
    target.big_yaw_target_angle = input.big_yaw.pos + soft_gain * center_error;

    const bool wz_ok = input.chassis.timestamp != 0 && input.now - input.chassis.timestamp <= 50;
    const float chassis_wz_ff_filt = chassis_wz_ff_lpf.update(wz_ok ? input.chassis.data.wz : target.chassis_wz);

    target.big_yaw_vel_ff = (0.90f * soft_gain) * target.small_yaw_vel_ff - 1.00f * chassis_wz_ff_filt;
}

static void scan_target_update(GimbalTarget& target,bool reset) {

        target.small_yaw_vel_ff = 0.0f;
        target.pitch_vel_ff_raw = 0.0f;
        target.feeder_target_speed = 0.0f;
        return;
    //注销扫描模式

    constexpr float kScanYawSpeed    = 2.2f;    // rad/s（~126 °/s，约 2.85 s 一圈）
    constexpr float kScanPitchCenter = -0.115f; // rad（[-0.30, +0.07] 中点）
    constexpr float kScanPitchAmp    = 0.185f;  // rad（覆盖 -17° ~ +4°）
    constexpr float kScanPitchFreq   = 0.85f;   // Hz（峰值 0.99 rad/s ≈ 57 °/s）
    constexpr float kDt              = 0.001f;  // s（1 kHz）
    static float pitch_phase = 0.0f;

    if (reset) {
        const float norm = std::clamp(
            (target.pitch_target_angle - kScanPitchCenter) / kScanPitchAmp, -1.0f, 1.0f
        );
        pitch_phase = std::asin(norm);
    }
    target.small_yaw_target_angle= app::wrap_angle(
        target.small_yaw_target_angle+kScanYawSpeed*kDt);

    target.small_yaw_vel_ff= kScanYawSpeed;

    pitch_phase += app::TWO_PI * kScanPitchFreq * kDt;
    if (pitch_phase >= app::TWO_PI)
        pitch_phase -= app::TWO_PI;

    target.pitch_target_angle = kScanPitchCenter + kScanPitchAmp*std::sin(pitch_phase);
    target.pitch_vel_ff_raw = app::TWO_PI * kScanPitchFreq * kScanPitchAmp * std::cos(pitch_phase);

    target.feeder_target_speed =0.0f;
}

enum class AimState : std::uint8_t
  { SCAN,
    LOCK,
    HOLD };

static void host_target_update(const GimbalInput& input, GimbalTarget& target, bool reset) {
    static AimState state = AimState::SCAN;
    static std::uint32_t lost_ms = 0;

    const bool fire_allowed = (input.rc.s_r == 1);
    target.fric_left_target_speed  = fire_allowed ? -33.0f : 0.0f;
    target.fric_right_target_speed = fire_allowed ?  33.0f : 0.0f;

    const auto& cmd = input.host_cmd;
    const bool has_target = input.host_cmd_ms != 0 && input.now - input.host_cmd_ms <= 200 &&
        cmd.valid != 0 && std::isfinite(cmd.yaw) && std::isfinite(cmd.pitch);

    if (reset) {
        state = AimState::SCAN;
        scan_target_update(target, true);
    }

    if (has_target) {
        state = AimState::LOCK;
        target.small_yaw_target_angle = cmd.yaw;
        target.pitch_target_angle     = cmd.pitch;
        target.small_yaw_vel_ff       = std::isfinite(cmd.yaw_vel) ? cmd.yaw_vel : 0.0f;
        target.pitch_vel_ff_raw       = std::isfinite(cmd.pitch_vel) ? cmd.pitch_vel : 0.0f;
        target.feeder_target_speed    = (fire_allowed && cmd.fire != 0) ? -4.0f : 0.0f;
        return;
    }

    target.feeder_target_speed = 0.0f;
    if (state == AimState::LOCK) {
        state = AimState::HOLD;
        lost_ms = input.now;
        target.small_yaw_vel_ff = 0.0f;
        target.pitch_vel_ff_raw = 0.0f;
    }
    else if (state == AimState::HOLD) {
        if (input.now - lost_ms >= 800) {
            state = AimState::SCAN;
            scan_target_update(target, true);
        }
    }
    else {
        scan_target_update(target, false);
    }
}

[[noreturn]] void gimbal_task(void*) {
    BSP_ASSERT(host_serial::init(E_USB_CDC_0));

    gimbal_init();
    ControlSource source = ControlSource::STOP;
    bool source_initialized = false;
    bool motors_were_online = false;
    GimbalTarget target{};

    uint8_t cont = 0;
    TickType_t wake = xTaskGetTickCount();

    for (;;) {
        const auto input = gimbal_input_update();

        // 上位机通信
     //   host_serial::process_rx();
        const auto& imu = input.imu;
        host_packets::Imu packet{};
        packet.timestamp = input.now;
        for (unsigned i = 0; i < 3; ++i) {
            packet.accel[i] = imu.accel[i];
            packet.gyro[i] = imu.gyro[i];
        }
        for (unsigned i = 0; i < 4; ++i) packet.quaternion[i] = imu.q[i];
        host_serial::send(packet);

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
                    host_target_update(input, target, source_changed);
                    big_yaw_follow_update(input, target);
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
                    0.602f - input.big_yaw.pos,
                    6.2831853f
                )
            };
            chassis_sender.send();
        }

        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1));
    }
}
#endif
