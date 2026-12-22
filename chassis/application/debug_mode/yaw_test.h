#pragma once
#include "axis_test.h"
#include "yaw_ident.h"
// wave_type 正弦/方波/三角坡，wave_loop 速度/角度。默认关闭，0.8 rad/s 或 0.15 rad，3 s。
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
extern volatile float yaw_speed_err;
/* 新控制器（LQR + ESO + bias）调试镜像：只台架固件有 */
extern volatile float yaw_dbg_e_theta;
extern volatile float yaw_dbg_e_omega;
extern volatile float yaw_dbg_ff_alpha;
extern volatile float yaw_dbg_ff_visc;
extern volatile float yaw_dbg_ff_coul;
extern volatile float yaw_dbg_tau_ff;
extern volatile float yaw_dbg_tau_p;
extern volatile float yaw_dbg_tau_d;
extern volatile float yaw_dbg_tau_i;
extern volatile float yaw_dbg_tau_lqr;
extern volatile float yaw_dbg_z1;
extern volatile float yaw_dbg_z2;
extern volatile float yaw_dbg_z3;
extern volatile float yaw_dbg_tau_eso;
extern volatile float yaw_dbg_tau_bias;
extern volatile float yaw_dbg_tau_cmd;
AxisTestInput YawTestUpdate(uint8_t permitted, float angle, float speed);
