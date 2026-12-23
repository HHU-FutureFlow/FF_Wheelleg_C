#pragma once
#include <stdint.h>

// 正式版与云台台架共用。先在调度前注册 CAN1，后由 INS 任务每 2 ms 发布一次。
void GimbalImuTxInit(void);
// CAN1 控制包发送前后成对调用，期间仅跳过姿态发送，不阻塞控制包。
uint8_t GimbalImuCommandIsBusy(void);
void GimbalImuCommandBusy(uint8_t busy);
void GimbalImuTxSend(float yaw_deg, float gyro_z_rad_s, float pitch_deg);
extern volatile uint32_t gimbal_imu_tx_drops; // 采样无效或本地未成功入邮箱
