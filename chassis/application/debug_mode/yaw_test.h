#pragma once
#include <stdint.h>
#include "axis_test.h"
#include "yaw_ident.h"
#include "vision_target_rx.h"
// wave_enable 非使能门控：云台板 bench_enable=1 时，本板 wave_enable=1 选本板目标波形，0 选视觉目标。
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
AxisTestInput YawTestUpdate(uint8_t permitted, float angle, float speed, float feedback,
                            VisionYawCommand *vision);
