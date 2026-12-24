#pragma once
#include <stdint.h>

// 台架云台 Yaw 上电/按键回正（仅 GIMBAL_BENCH）：IMU 始终为闭环反馈，绝对编码器只负责机头零位与到位判据。
// 上电首次在偏置装载窗口把 IMU 输出零点对齐编码器偏角，再驱动回正到编码器零位；后续按键/EP 只回正不改偏置。
typedef enum
{
    YAW_HOME_CTRL_NORMAL = 0, // 不接管，走原正常目标源与使能门控
    YAW_HOME_CTRL_DRIVE,      // 接管出力回正，目标角取 *target_rad
    YAW_HOME_CTRL_HOLD_OFF    // 接管但撤力（偏置装载准备期/故障保护），目标由 YawReset 锚定反馈
} YawHomeCtrl_e;

extern volatile uint8_t yaw_home_auto_enable;   // 默认 1：上电自动触发一次回正（含首次 IMU 零点装载）
extern volatile uint8_t yaw_home_need_enable;   // 默认 1：运行中按键/EP 重触发要求 bench_enable=1
extern volatile uint8_t yaw_home_trigger;       // EP 写 1 触发一次回正（模块消费后清 0）
extern volatile float yaw_home_speed;           // 默认 1.5 rad/s，回正目标角推进限速
extern volatile float yaw_home_enc_tol;         // 默认 0.01 rad（约 0.57°），编码器零位到位容差
extern volatile float yaw_home_still_rad_s;     // 默认 0.05 rad/s，判到位转速阈值
extern volatile uint32_t yaw_home_settle_ms;    // 默认 200 ms，到位稳定持续时间
extern volatile uint32_t yaw_home_timeout_ms;   // 默认 5000 ms，单次转动回正超时
extern volatile uint8_t yaw_home_state;         // 观测：0 等上电 1 装载IMU零点 2 回正转动 3 完成 4 故障
extern volatile uint8_t yaw_home_fault;         // 观测：0 正常，1 回正超时/反馈丢失/反向异常

void YawHomeInit(void);
YawHomeCtrl_e YawHomeStep(uint8_t feedback_ok, float feedback, float rel_enc_rad,
                          float speed_rad_s, uint8_t bench_enable_on, uint8_t home_key_edge,
                          float *target_rad);
