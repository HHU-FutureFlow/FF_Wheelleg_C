#include "dm4310_config.h"

// DM4310 默认量程，与 Yaw 轴统一。
const DMMotorRange_s dm4310_range = {12.5f, 30.0f, 10.0f};
const uint8_t dm4310_calibrated = 1;
