#pragma once
#include <stdint.h>

// 仅底盘板 Yaw 任务写入。valid 为 0 时角度保留末值，不可用于控制。
extern volatile float yaw_actual_angle;   // 本次同步后的连续角，rad，左正
extern volatile float yaw_relative_angle; // 相对车头的最短偏角，rad，±π 同向
extern volatile uint8_t yaw_position_valid;
extern volatile float yaw_net_angle;      // 自首次有效反馈以来的净转角，rad
extern volatile int32_t yaw_net_turns;    // 完整净圈数，朝零截断
extern volatile uint8_t yaw_history_valid; // 中途失联后不再保证上电累计值

void YawPositionReset(void);
// raw 为本帧 MIT 位置，total 为驱动按通信量程展开后的位置。
uint8_t YawPositionUpdate(uint8_t online, float raw, float total, float zero, int8_t sign);
