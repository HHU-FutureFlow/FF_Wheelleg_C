#pragma once
#include <stdint.h>

// 台架专用（仅 GIMBAL_BENCH）：接收底盘 Yaw 回正模块经 CAN1 0x31D 发来的 IMU yaw 零点装载目标，
// 在 INS 输出层按平滑速率调整 ins_yaw_offset_deg，使 att->Yaw 平滑过渡到编码器偏角坐标，
// 避免单帧大跳变导致底盘连续角展开（unwrap）误判圈数；窗口结束后偏置冻结。
extern volatile float imu_zero_track_deg_per_s; // 默认 500 deg/s，偏置装载平滑过渡速率
extern volatile float imu_zero_smooth_deg;      // 观测：当前平滑后的连续输出 yaw（deg）
extern volatile uint32_t imu_zero_rx_count;     // 观测：有效 0x31D 接收帧计数

// 返回最近收到的目标角及对应接收计数，未收到时计数为零。
float ImuYawZeroLastTarget(uint32_t *count);
void ImuYawZeroRxInit(void);
// 在 StartINSTASK 内、INS_Task() 之前以 1 kHz 调用，确保同一拍 INS 输出与 0x315/自瞄立即使用新偏置。
void ImuYawZeroRxStep(void);
