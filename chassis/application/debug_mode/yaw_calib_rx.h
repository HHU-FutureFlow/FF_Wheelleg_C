#pragma once
#include <stdint.h>

// 仅供 EP 标定。离线保留末值。原始航向 ±180°，偏置和平滑值为连续角。
// 计数为零时尚无重定位指令。目标和平滑值只表示上次装载状态。
extern volatile float yaw_imu_raw_deg, yaw_imu_offset_deg;
extern volatile float yaw_imu_zero_target_deg, yaw_imu_zero_smooth_deg;
extern volatile uint32_t yaw_imu_zero_rx_count, yaw_calib_age_ms;
extern volatile uint8_t yaw_calib_online;
void YawCalibRxInit(void);
void YawCalibRxUpdate(void);
