#ifndef GIMBAL_PITCH_H
#define GIMBAL_PITCH_H

#include <stdint.h>
#include "pitch_params.h"

// 普通云台板在 BSPInit 后、DMMotorControlInit 前调用一次。CAN2 收发 ID 均为 7。
void GimbalPitchInit(void);
// 500 Hz，正式版对地水平为零，上仰为正，机械保护独立使用电机角。
void GimbalPitchControl(void);

#if GIMBAL_BENCH
extern volatile float pitch_target_angle_deg, pitch_actual_angle_deg, pitch_actual_speed_deg;
extern volatile float pitch_speed_ref_deg, pitch_feedback_angle_deg, pitch_feedback_speed_deg;
extern volatile float pitch_angle_err_deg, pitch_imu_diff_deg;
extern volatile uint8_t pitch_encoder_online;
extern volatile float pitch_encoder_raw_rad; // 未扣机械零点的电机展开角
// 上电 Pitch 自动回水平（仅台架，上电一次；正常手动重触发 Yaw 回正不影响 Pitch）
extern volatile uint8_t pitch_home_auto_enable; // 默认 1
extern volatile float pitch_home_speed;         // 默认 1.0 rad/s 回正目标斜坡速率
extern volatile float pitch_home_tol;           // 默认 0.02 rad 水平判据
extern volatile float pitch_home_still_rad_s;   // 默认 0.05 rad/s 静止判据
extern volatile uint32_t pitch_home_settle_ms;  // 默认 200 ms 稳定保持时间
extern volatile uint32_t pitch_home_timeout_ms; // 默认 4000 ms 回正超时
extern volatile uint8_t pitch_home_state;       // 0 等反馈 / 1 回正中 / 2 水平保持 / 3 异常退出 / 4 已交权
#endif
extern PITCH_PARAM float pitch_brake_inertia; // 0.0118 kg·m²
extern PITCH_PARAM float pitch_brake_load;    // 0.47 N·m
// 两种构建共用同一机械标定。
extern volatile float pitch_target_angle; // 默认 0.0f pitch 目标角度，rad（水平为 0，上仰为正）
extern PITCH_PARAM float pitch_zero_angle; // -2.682 rad
extern PITCH_PARAM int8_t pitch_sign; // -1，反馈与输出同向变换
extern PITCH_PARAM float pitch_angle_kp; // 32（2026-12-27 正式/台架统一）
extern PITCH_PARAM float pitch_angle_ki; // 默认 0.0f 角度环 Ki（正式/台架统一）
extern PITCH_PARAM float pitch_angle_kd; // 默认 0.0f 角度环 Kd
extern PITCH_PARAM float pitch_speed_kp; // 0.51（正式/台架统一）
extern PITCH_PARAM float pitch_speed_ki; // 0
extern PITCH_PARAM float pitch_speed_kd; // 0.0015
extern PITCH_PARAM float pitch_angle_max_speed; // 默认 2.84f 外环输出限幅，rad/s（正式/台架统一）
extern PITCH_PARAM float pitch_torque_max; // 7 N·m（2026-12-25 正式/台架统一）
extern volatile float pitch_debug_velocity_f; // 调试用：滤波后速度反馈，rad/s
extern PITCH_PARAM uint8_t pitch_notch_enable; // 默认 1 1=速度反馈过陷波，0=旁路
extern PITCH_PARAM float pitch_notch_f0_hz; // 默认 47.0f 陷波中心频率，Hz
extern PITCH_PARAM float pitch_notch_q; // 默认 4.0f 陷波 Q，越大越窄
extern volatile float pitch_debug_velocity_pid; // 调试用：送进 PID 的速度（过陷波后），rad/s
#include "pitch_compensation.h"
extern PITCH_PARAM float pitch_limit_max; // +0.62520 rad，机械上限
extern PITCH_PARAM float pitch_limit_min; // -0.56119 rad，机械下限
extern PITCH_PARAM float pitch_limit_margin; // 默认 0.02f 预警额外余量，rad
extern PITCH_PARAM float pitch_limit_delay_s; // 默认 0.02f 刹车生效延迟，s
extern PITCH_PARAM float pitch_brake_torque; // 默认 0.8f 刹车时反向力矩，N·m
extern volatile float pitch_limit_a_brake; // 估算刹车减速度，rad/s²
extern volatile float pitch_warn_angle_max; // 上限预警线，rad
extern volatile float pitch_warn_angle_min; // 下限预警线，rad
extern volatile float pitch_stop_dist; // 当前速度需要的停止距离，rad
extern volatile uint8_t pitch_limit_warn; // 1=进入预警区
extern volatile uint8_t pitch_limit_brake; // 1=正在刹车
extern volatile float pitch_debug_angle_err; // 角度误差，rad
extern volatile float pitch_debug_speed_err; // 速度误差 = 速度目标 - 实测速度，rad/s
extern volatile float pitch_debug_speed_ref; // 角度环输出/速度目标，rad/s
extern volatile float pitch_debug_torque; // 速度环输出/下发力矩，N·m

#endif
