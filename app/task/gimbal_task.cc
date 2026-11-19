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
#ifdef COMPILE_GIMBAL
using motor::dji;
using motor::dm;
#include <algorithm>



static dji fric_left("fric_left", dji::M3508,
                     {0x01, E_CAN_1, dji::CURRENT},100);

static dji fric_right("fric_right", dji::M3508,
                      {0x02, E_CAN_1, dji::CURRENT},100);

static dji feeder("feeder", dji::M2006,
                  {0x03, E_CAN_1, dji::CURRENT},100);

static dji small_yaw("small_yaw", dji::GM6020,
                     {0x01, E_CAN_1, dji::CURRENT},100);
static dm pitch("pitch", {
    .slave_id = 0x08, .master_id = 0x07,
    .port = E_CAN_2, .mode = dm::MIT,
    .p_max = 3.14159265358979323846f,
    .v_max = 30.0f,
    .t_max = 10.0f
});

static dm big_yaw("big_yaw", {
    .slave_id = 0x06, .master_id = 0x05,
    .port = E_CAN_3, .mode = dm::MIT,
    .p_max = 3.14159265358979323846f,
    .v_max = 30.0f,
    .t_max = 10.0f
});

static void init_gimbal_motors() {
    fric_left.init();
    fric_right.init();
    feeder.init();
    small_yaw.init();
    pitch.init();
    big_yaw.init();

    pitch.reset();
    big_yaw.reset();

    os::task::sleep(100);

    pitch.enable();
    big_yaw.enable();
}

[[noreturn]] void gimbal_task(void*) {
    init_gimbal_motors();
    uint8_t cont = 0;
    uint32_t last_wake = xTaskGetTickCount();
    for (;;) {
        const auto remote = rc::dr16::state();

        float small_yaw_target_speed = 0.0f;
        float pitch_target_speed = 0.0f;
        float chassis_vx = 0.0f;
        float chassis_vy = 0.0f;
        float chassis_wz = 0.0f;

        if (remote.s_r == 0 && remote.timestamp != 0 &&
                    bsp_time_get_ms() - remote.timestamp <= 100) {

            small_yaw_target_speed = -remote.rc_r[0] * 0.0104719755f;
            pitch_target_speed = remote.rc_r[1] * 0.0034906585f;

            chassis_vx = remote.rc_l[1] / 660.0f;
            chassis_vy = -remote.rc_l[0] / 660.0f;
            chassis_wz = std::clamp(
                -remote.reserved / 660.0f, -1.0f, 1.0f
            );
                    }
        pitch.control(0, 0, 0, 0, 0);
        big_yaw.control(0, 0, 0, 0, 0);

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