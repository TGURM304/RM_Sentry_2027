#include "utils/os.h"
[[noreturn]] void gimbal_task(void*) {


    for (;;) {

        os::task::sleep(1);
    }
}