#pragma once
#include <stdint.h>

// 台架反馈和绘图共用零点。连续角单位 °。仅撤力静止时估计零点，运行中锁定。
extern volatile uint8_t yaw_align_enable; // 默认 1，0 旁路，显示未对齐的连续角
extern volatile uint8_t yaw_align_reset;  // 写 1 请求重采，下次静止对齐后清零
extern volatile uint8_t yaw_align_valid;  // 1 表示本轮两路零点可用
extern volatile float yaw_plot_target_deg, yaw_plot_encoder_deg, yaw_plot_imu_deg;
extern volatile float yaw_plot_encoder_err_deg, yaw_plot_imu_err_deg, yaw_plot_sensor_err_deg;

// 将当前 IMU 连续角映射到编码器起始坐标，返回 rad。
float YawAlignedImuAngle(void);

// 在编码器和 IMU 快照更新后调用，不回写控制目标和反馈。
void YawAlignmentUpdate(uint8_t running, float target_deg, float encoder_deg,
                        float speed_rad_s, uint8_t position_valid);
