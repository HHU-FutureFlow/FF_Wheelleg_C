#pragma once
#include <stdint.h>
#include "yaw_params.h"

// 目标角速度前馈，独立于力矩补偿开关。默认开启，零增益时仅观测。
extern YAW_PARAM uint8_t yaw_rate_ff_enable;
extern YAW_PARAM float yaw_rate_ff_gain;   // 0.3（2026-12-25 正式/台架统一），无量纲，范围 0..1
extern YAW_PARAM float yaw_rate_ff_lpf_hz; // 台架 38 Hz，正式版 200 Hz
extern YAW_PARAM float yaw_rate_ff_max;    // 台架 7，正式版 5 rad/s，增益前限幅
extern volatile float yaw_rate_ff_raw, yaw_rate_ff_filtered, yaw_rate_ff_output; // rad/s
void YawRateFFReset(void);
float YawRateFFUpdate(float target, uint8_t source);
// 2026-12-22 台架初拟，未闭环验证。正反转各四项 N·m，按 IMU 航向拟合。
extern YAW_PARAM float yaw_angle_ff_gain; // 默认 0.3，0 关闭，范围 0..1
extern YAW_PARAM float yaw_ff_pos_sin, yaw_ff_pos_cos, yaw_ff_pos_sin2, yaw_ff_pos_cos2;
extern YAW_PARAM float yaw_ff_neg_sin, yaw_ff_neg_cos, yaw_ff_neg_sin2, yaw_ff_neg_cos2;
extern volatile float yaw_angle_ff_torque; // 实际叠加的周期项 N·m
extern YAW_PARAM uint8_t yaw_leso_enable; // 0 关闭，1 观测
extern YAW_PARAM float yaw_leso_b0, yaw_leso_wo; // 147 (kg·m²)^-1、60 rad/s
extern YAW_PARAM float yaw_leso_gain, yaw_leso_torque_max; // 台架 0.08，正式版 0.62，0 仅观测，限幅 0.5 N·m
extern volatile float yaw_leso_disturbance, yaw_leso_torque; // 估计外力矩和补偿量 N·m
void YawLesoReset(void);
float YawLesoUpdate(float speed, uint8_t source, uint8_t online);
void YawLesoRecord(float applied, float feedforward);
float YawAngleFeedforward(float heading, float ref, uint8_t online);
extern YAW_PARAM uint8_t yaw_ff_enable;
extern YAW_PARAM uint8_t yaw_ff_accel_enable;
extern YAW_PARAM float yaw_ff_g_sin;
extern YAW_PARAM float yaw_ff_g_cos;
extern YAW_PARAM float yaw_ff_friction;
extern YAW_PARAM float yaw_ff_friction_hi;
extern YAW_PARAM float yaw_ff_friction_lo;
extern YAW_PARAM float yaw_ff_friction_b;
extern YAW_PARAM float yaw_ff_kick_torque;
extern YAW_PARAM float yaw_ff_kick_decay_tau_s;
extern YAW_PARAM float yaw_ff_velocity;
extern YAW_PARAM float yaw_ff_inertia;
extern YAW_PARAM float yaw_reverse_torque;
extern YAW_PARAM float yaw_reverse_time_s;
extern YAW_PARAM float yaw_brake_gain;
extern YAW_PARAM float yaw_brake_extra_max;
extern YAW_PARAM float yaw_zero_damping;
extern volatile float yaw_debug_ff;
#if GIMBAL_BENCH
// 置 0 选回本地估算。两项分别受原速度、加速度前馈总开关控制。
extern YAW_PARAM uint8_t yaw_vision_vel_ff_enable, yaw_vision_acc_ff_enable;
extern YAW_PARAM float yaw_vision_vel_gain; // 默认 1.16，无量纲
extern YAW_PARAM float yaw_vision_inertia;  // 默认 0.0003 N·m/(rad/s²)，视觉台架整定
float YawVisionComp(float angle, float speed, float ref, float acc);
#endif
void YawCompReset(void);
float YawComp(float angle, float speed, float ref);
