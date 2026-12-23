#pragma once
#include <stdint.h>
extern volatile uint8_t pitch_vision_enable; // 默认关闭，1 选择视觉角度，仍需本轴出力授权
#include "axis_test.h"
#include "pitch_ident.h"
// wave_type 正弦/方波/三角坡，wave_loop 速度/角度。默认关闭，0.8 rad/s 或 0.15 rad，3 s。
// i_max 为积分输出限制，d_tau 为微分滤波时间常数 s，0 旁路。
extern volatile uint8_t pitch_wave_enable; // 默认 0，写 1 启用波形
extern volatile uint8_t pitch_wave_type; // 默认 0 正弦
extern volatile uint8_t pitch_wave_loop; // 默认 1 角度环，0 速度环
extern volatile float pitch_wave_angle_amp; // 默认 0.15 rad
extern volatile float pitch_wave_speed_amp; // 默认 0.3 rad/s
extern volatile float pitch_wave_period; // 默认 1 s
extern volatile float pitch_wave_duty;
extern volatile float pitch_wave_phase;
extern volatile float pitch_wave_offset;
extern volatile uint8_t pitch_wave_running;
extern volatile float pitch_wave_value;
extern volatile uint8_t pitch_test_conflict;
extern volatile float pitch_actual_angle;
extern volatile float pitch_actual_torque; // 电机反馈换算至轴方向，N·m
extern volatile float pitch_actual_speed;
extern volatile float pitch_pid_torque;
extern volatile float pitch_angle_i_max;
extern volatile float pitch_speed_i_max; // 默认 2 N·m
extern volatile float pitch_angle_d_tau;
extern volatile float pitch_speed_d_tau; // 默认 0.001 s
AxisTestInput PitchTestUpdate(uint8_t permitted, float angle, float speed, float feedback_angle);
