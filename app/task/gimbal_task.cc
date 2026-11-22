//
// Created by Interweave on 2026/11/22.
//
// bsp_usb_init
#include "utils/os.h"

#include "app_config.hpp"

[[noreturn]] void gimbal_task(void* args) {
    for (;;) {
        os::task::sleep(1);
    }
}
