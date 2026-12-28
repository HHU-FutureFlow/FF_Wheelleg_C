#pragma once
#include <stdint.h>
#include "pitch_params.h"
// 正式版与台架共用重力和摩擦模型，参数见手动调参手册。
extern PITCH_PARAM uint8_t pitch_ff_enable;
extern PITCH_PARAM uint8_t pitch_ff_accel_enable;
extern PITCH_PARAM float pitch_rate_ff_gain; // 1.19，目标角速度前馈增益
extern PITCH_PARAM float pitch_target_inertia; // 0.0178 kg·m²，目标角加速度前馈
extern PITCH_PARAM float pitch_ff_g_sin; // 默认 -0.095 N·m（2026-12-27 正式/台架统一）
extern PITCH_PARAM float pitch_ff_g_cos; // 默认 -0.205 N·m（2026-12-27 正式/台架统一）
extern PITCH_PARAM float pitch_ff_friction; // 默认 0.11 N·m，沿目标速度方向
extern PITCH_PARAM float pitch_ff_friction_hi;
extern PITCH_PARAM float pitch_ff_friction_lo;
extern PITCH_PARAM float pitch_ff_friction_b;
extern PITCH_PARAM float pitch_ff_kick_torque;
extern PITCH_PARAM float pitch_ff_kick_decay_tau_s;
extern PITCH_PARAM float pitch_ff_velocity; // 0.017 N·m/(rad/s)
extern PITCH_PARAM float pitch_ff_inertia;
extern PITCH_PARAM float pitch_reverse_torque;
extern PITCH_PARAM float pitch_reverse_time_s;
extern PITCH_PARAM float pitch_brake_gain; // 0.48 N·m/(rad/s)
extern PITCH_PARAM float pitch_brake_extra_max; // 1 N·m
extern PITCH_PARAM float pitch_zero_damping; // 0.3 N·m/(rad/s)
extern volatile float pitch_debug_ff;
void PitchCompReset(void);
// 目标速度 rad/s、加速度 rad/s²，缺失时传 NAN。速度叠加后限幅，惯量补偿只选一路。
float PitchRateFF(float ref, float target_rate, float max_speed);
float PitchComp(float angle, float speed, float ref, float target_acc);
