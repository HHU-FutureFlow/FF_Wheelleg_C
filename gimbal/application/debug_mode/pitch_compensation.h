#pragma once
#include <stdint.h>
// 台架补偿全部开启，力矩和增益初值为零。单位与符号见手动调参手册。
extern volatile uint8_t pitch_ff_enable;
extern volatile uint8_t pitch_ff_accel_enable;
extern volatile float pitch_ff_g_sin; // 默认 −0.15 N·m
extern volatile float pitch_ff_g_cos; // 默认 −0.15 N·m
extern volatile float pitch_ff_friction; // 默认 0.255 N·m，沿目标速度方向
extern volatile float pitch_ff_friction_hi;
extern volatile float pitch_ff_friction_lo;
extern volatile float pitch_ff_friction_b;
extern volatile float pitch_ff_kick_torque;
extern volatile float pitch_ff_kick_decay_tau_s;
extern volatile float pitch_ff_velocity;
extern volatile float pitch_ff_inertia;
extern volatile float pitch_reverse_torque;
extern volatile float pitch_reverse_time_s;
extern volatile float pitch_brake_gain;
extern volatile float pitch_brake_extra_max;
extern volatile float pitch_zero_damping;
extern volatile float pitch_debug_ff;
void PitchCompReset(void);
float PitchComp(float angle, float speed, float ref);
