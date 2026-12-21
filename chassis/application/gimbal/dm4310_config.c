#include "dm4310_config.h"

// DM4310 出厂默认量程 PMAX/VMAX/TMAX = 12.5/30/10（电机 ID 外参数未改过，未经上位机核对）。
// 不沿用 dmmotor.h 全局宏 12.5/45/54——那是 DM8009 腿电机的量程。
const DMMotorRange_s dm4310_range = {12.5f, 30.0f, 10.0f};
const uint8_t dm4310_calibrated = 1;
