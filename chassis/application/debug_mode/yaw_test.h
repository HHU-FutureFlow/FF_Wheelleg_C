#pragma once
#include <stdint.h>
extern volatile uint8_t yaw_vision_enable; // 默认关闭，1 选择视觉角度，仍需本轴出力授权
#include "axis_test.h"
#include "yaw_ident.h"
// wave_type 正弦/方波/三角坡，wave_loop 速度/角度。默认关闭，角度正弦 0.10 rad，周期 0.125 s，速度幅值 0.5 rad/s。
// i_max 为积分输出限制，d_tau 为微分滤波时间常数 s，0 旁路。
extern volatile uint8_t yaw_wave_enable;
extern volatile uint8_t yaw_wave_type;
extern volatile uint8_t yaw_wave_loop;
extern volatile float yaw_wave_angle_amp;
extern volatile float yaw_wave_speed_amp;
extern volatile float yaw_wave_period;
extern volatile float yaw_wave_duty;
extern volatile float yaw_wave_phase;
extern volatile float yaw_wave_offset;
extern volatile uint8_t yaw_wave_running;
extern volatile float yaw_wave_value;
extern volatile uint8_t yaw_test_conflict;
extern volatile float yaw_actual_torque; // 电机反馈换算至轴方向，N·m
extern volatile float yaw_actual_speed;
extern volatile float yaw_pid_torque;
extern volatile float yaw_angle_i_max;
extern volatile float yaw_speed_i_max;
extern volatile float yaw_angle_d_tau;
extern volatile float yaw_speed_d_tau;
extern volatile uint8_t yaw_ramp_test;
extern volatile uint8_t yaw_inertia_test;
extern volatile float yaw_angle_err;
extern volatile float yaw_angle_err_deg; // 目标减反馈，°，EP 可直接对照 ±0.6°
extern volatile float yaw_speed_err;
extern volatile float yaw_wave_value_deg;   // 度数镜像：激励目标，°/s（角度环时 °）
extern volatile float yaw_speed_ref_deg;    // 度数镜像：速度环最终目标，°/s
extern volatile float yaw_actual_speed_deg; // 度数镜像：实际速度，°/s
extern volatile float yaw_feedback_angle_deg, yaw_feedback_speed_deg; // 所选反馈，°、°/s
AxisTestInput YawTestUpdate(uint8_t permitted, float angle, float speed, float feedback);
