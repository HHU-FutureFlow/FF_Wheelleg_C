#ifndef GIMBAL_PITCH_H
#define GIMBAL_PITCH_H

#include <stdint.h>

// 普通云台板在 BSPInit 后、DMMotorControlInit 前调用一次。CAN2 收发 ID 均为 7。
void GimbalPitchInit(void);
// 固定每 2 ms 调用。目标为相对机械水平的弧度，上仰为正。
// 停机时目标跟随反馈。遥控停机或反馈超时撤力，调用方负责目标范围。
void GimbalPitchControl(void);

// 台架覆盖速度与力矩限制，补偿初值见 debug_mode/pitch_compensation.h。
// 以下前馈默认值仅对应正式固件。制动模型在台架独立设置。
#if GIMBAL_BENCH
extern volatile float pitch_brake_inertia; // 0.0118 kg·m²
extern volatile float pitch_brake_load;    // 0.47 N·m
#endif
// 默认值及标定注释来自 application.1，未在本机复测。陷波频率和 Q 仅初始化时生效。
extern volatile float pitch_target_angle; // 默认 0.0f pitch 目标角度，rad（水平为 0，上仰为正）
extern volatile float pitch_zero_angle; // 默认 -2.7281227f 现场水平时读到的原始角度，作为水平 0° 基准，rad
extern volatile int8_t pitch_sign; // 默认 1 角度/力矩统一方向（2026-12-19 零力矩标定：旧的 pitch_sign=-1 下俯为正，反了；+1 后上仰为正）
extern volatile float pitch_angle_kp; // 默认 4.0f 角度环 Kp
extern volatile float pitch_angle_ki; // 默认 0.0f 角度环 Ki
extern volatile float pitch_angle_kd; // 默认 0.0f 角度环 Kd
extern volatile float pitch_speed_kp; // 默认 1.2f 速度环 Kp（0.85→1.2，净阻尼就是 Kp，提到 1.2 压 8/16 Hz 纹波）
extern volatile float pitch_speed_ki; // 默认 0.0f 速度环 Ki（1.0→0：稳态由 FF 负责，Ki 只剩 WAIT 期积分+0.054 抬高起步超调）
extern volatile float pitch_speed_kd; // 默认 0.0f 速度环 Kd
extern volatile float pitch_angle_max_speed; // 默认 2.0f 外环输出限幅，rad/s
extern volatile float pitch_torque_max; // 默认 2.0f 内环输出/力矩限幅，N·m（1.0→2.0，让斜坡能推过静摩擦）
extern volatile float pitch_debug_velocity_f; // 调试用：滤波后速度反馈，rad/s
extern volatile uint8_t pitch_notch_enable; // 默认 1 1=速度反馈过陷波，0=旁路
extern volatile float pitch_notch_f0_hz; // 默认 47.0f 陷波中心频率，Hz
extern volatile float pitch_notch_q; // 默认 4.0f 陷波 Q，越大越窄
extern volatile float pitch_debug_velocity_pid; // 调试用：送进 PID 的速度（过陷波后），rad/s
extern volatile uint8_t pitch_ff_enable; // 默认 1 1=开启前馈，0=关闭（用于对比）
extern volatile uint8_t pitch_ff_accel_enable; // 默认 1 1=开启加速度（惯量）前馈
extern volatile float pitch_ff_g_sin; // 默认 -0.12f 重力前馈 sin 系数，N·m（双方向拟合 2026-12-19：上仰/下俯 0.2 rad/s）
extern volatile float pitch_ff_g_cos; // 默认 0.109f 重力前馈 cos 系数，N·m（2026-12-19 斜坡标定：angle≈0 处重力 0.1088）
extern volatile float pitch_ff_gravity_max; // 默认 0.19f 重力前馈幅值，N·m（刹车距离估算用最坏情况）
extern volatile float pitch_ff_friction; // 默认 0.28f 摩擦前馈常数，N·m（刹车距离估算与兜底用；2026-12-19 匀速实测 0.2 rad/s 处 0.28）
extern volatile float pitch_ff_friction_hi; // 默认 0.285f 摩擦前馈曲线：零速拦截，N·m（实测 0.2→0.294，0.4→0.302，0.6→0.312，几乎平）
extern volatile float pitch_ff_friction_b; // 默认 0.045f 摩擦前馈曲线：斜率，N·m/(rad/s)（0.4 速度区间只涨 0.018）
extern volatile float pitch_ff_friction_lo; // 默认 0.285f 摩擦前馈曲线：下限，N·m
extern volatile float pitch_ff_kick_torque; // 默认 0.03f 起步补的静摩擦差 = 静摩擦 0.31 − 动摩擦 0.28，N·m（没动时给，动起来衰减）
extern volatile float pitch_ff_kick_decay_tau_s; // 默认 0.05f 动起来后静摩擦差回落的时间常数，s（硬切会在切换点抖一下）
extern volatile float pitch_ff_inertia; // 默认 0.0118f 转动惯量，kg·m²（实测 5 组均值 0.0118）
extern volatile float pitch_debug_ff; // 当前前馈总力矩，N·m
extern volatile float pitch_limit_max; // 默认 0.582f 机械上限位实测值，rad（2026-12-19 零力矩标定：上仰停点）
extern volatile float pitch_limit_min; // 默认 -0.601f 机械下限位实测值，rad（2026-12-19 零力矩标定：下俯停点）
extern volatile float pitch_limit_margin; // 默认 0.02f 预警额外余量，rad
extern volatile float pitch_limit_delay_s; // 默认 0.02f 刹车生效延迟，s
extern volatile float pitch_brake_torque; // 默认 0.8f 刹车时反向力矩，N·m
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
