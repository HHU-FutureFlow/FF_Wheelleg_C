#pragma once
#include <stdint.h>

// 台架角度和速度独立选择，默认 1 IMU，0 电机。切源立即生效。
extern volatile uint8_t yaw_angle_source, yaw_speed_source;

// 20 ms 无新帧离线，读数保留末值，恢复首帧重新建立连续角。
#define GIMBAL_IMU_TIMEOUT_MS 20u
extern volatile float yaw_imu_angle, yaw_imu_angle_deg; // 连续航向 rad、°
extern volatile float yaw_imu_speed, yaw_imu_speed_deg; // BMI088 Z 轴 rad/s、°/s
extern volatile float yaw_imu_diff_deg; // 编码器减 IMU，回绕到 ±180°，两路有效时更新
extern volatile float pitch_imu_angle_deg;              // 现有姿态解算 Pitch，°
extern volatile uint8_t gimbal_imu_online;
extern volatile uint32_t gimbal_imu_age_ms; // 无首帧时 UINT32_MAX
extern volatile uint32_t gimbal_imu_rx_count, gimbal_imu_lost_count;
extern volatile uint16_t gimbal_imu_seq;

void GimbalImuRxInit(void);
void GimbalImuRxUpdate(void);
