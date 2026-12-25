#pragma once
#include <stdint.h>
#include "pitch_params.h"

#define PITCH_DEG_PER_RAD 57.29577951f
#define PITCH_IMU_TIMEOUT_MS 10u

// 云台俯仰 IMU 反馈，正式版与台架共用，不再切源。
extern PITCH_PARAM int8_t pitch_imu_sign; // 默认 -1，本机上仰时原始 Roll 减小
extern PITCH_PARAM float pitch_imu_zero_deg; // 默认 0，枪管水平时的原始 INS.Roll，°
extern volatile float pitch_imu_raw_deg, pitch_imu_raw_speed; // °、rad/s
extern volatile float pitch_imu_angle, pitch_imu_angle_deg; // rad、°
extern volatile float pitch_imu_speed, pitch_imu_speed_deg; // rad/s、°/s
extern volatile uint32_t pitch_imu_age_ms, pitch_imu_seq;
extern volatile uint8_t pitch_imu_online;

// INS 任务单写，控制任务在同一时刻读取姿态与角速度，读取失败不沿用旧样本控制。
// 返回用于 0x315 的物理俯仰角（°），无效时返回 NAN。
float PitchImuPublish(float deg, float gyro_y, uint8_t valid);
uint8_t PitchImuUpdate(uint8_t running);
