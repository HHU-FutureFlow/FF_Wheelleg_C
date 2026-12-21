#pragma once
#include "dmmotor.h"

// 量程与机械方向确认后在 dm4310_config.c 填写。锁定时反馈仅用于核对通信。
extern const DMMotorRange_s dm4310_range;
extern const uint8_t dm4310_calibrated;
