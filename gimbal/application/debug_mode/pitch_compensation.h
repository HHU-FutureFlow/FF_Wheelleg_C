#pragma once
#include <stdint.h>
#include "pitch_params.h"
// 正式版与台架共用重力和摩擦模型，参数见手动调参手册。
extern PITCH_PARAM uint8_t pitch_ff_enable;
extern PITCH_PARAM uint8_t pitch_ff_accel_enable;
extern PITCH_PARAM float pitch_ff_g_sin; // 默认 −0.15 N·m
extern PITCH_PARAM float pitch_ff_g_cos; // 默认 −0.15 N·m
extern PITCH_PARAM float pitch_ff_friction; // 默认 0.255 N·m，沿目标速度方向
extern PITCH_PARAM float pitch_ff_friction_hi;
extern PITCH_PARAM float pitch_ff_friction_lo;
extern PITCH_PARAM float pitch_ff_friction_b;
extern PITCH_PARAM float pitch_ff_kick_torque;
extern PITCH_PARAM float pitch_ff_kick_decay_tau_s;
extern PITCH_PARAM float pitch_ff_velocity;
extern PITCH_PARAM float pitch_ff_inertia;
extern PITCH_PARAM float pitch_reverse_torque;
extern PITCH_PARAM float pitch_reverse_time_s;
extern PITCH_PARAM float pitch_brake_gain;
extern PITCH_PARAM float pitch_brake_extra_max;
extern PITCH_PARAM float pitch_zero_damping;
extern volatile float pitch_debug_ff;
void PitchCompReset(void);
float PitchComp(float angle, float speed, float ref);
