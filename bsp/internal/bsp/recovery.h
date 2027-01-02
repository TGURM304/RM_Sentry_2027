#pragma once

#include <stdbool.h>

#include "bsp/def.h"

bsp_status_t bsp_recovery_init(void);
void usb_poll_endpoints(bool from_timer);
