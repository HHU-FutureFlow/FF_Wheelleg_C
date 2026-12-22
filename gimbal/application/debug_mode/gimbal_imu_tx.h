#pragma once
#include <stdint.h>

// 仅云台台架。先在调度前注册 CAN1，后由 INS 任务每 2 ms 发布一次。
void GimbalImuTxInit(void);
void GimbalImuTxSend(float yaw_deg, float gyro_z_rad_s, float pitch_deg);
extern volatile uint32_t gimbal_imu_tx_drops; // 采样无效或本地未成功入邮箱
