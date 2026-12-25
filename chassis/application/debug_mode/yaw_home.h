#pragma once
#include <stdint.h>

// 台架云台 Yaw 上电/重触发回正（仅 GIMBAL_BENCH）：一次性执行「电机回编码器零位 → 重写 IMU yaw 零点偏置」后彻底交权。
// 完成后进 S_DONE 走正常目标源与使能门控，无常驻回正保护；超时/失败仅置 yaw_home_fault=1 观测并交还正常控制，不锁死电机。
typedef enum
{
    YAW_HOME_CTRL_NORMAL = 0, // 不接管，走原正常目标源与使能门控
    YAW_HOME_CTRL_DRIVE,      // 接管出力回正，目标角取 *target_rad
    YAW_HOME_CTRL_HOLD_OFF    // 接管但撤力（零点偏置装载窗口期），目标由 YawReset 锚定反馈
} YawHomeCtrl_e;

extern volatile uint8_t yaw_home_auto_enable;   // 默认 1：上电自动执行一次完整回正（回编码器零位并重定位 IMU yaw 零点）
extern volatile uint8_t yaw_home_need_enable;   // 默认 1：运行中按键/EP 重触发要求跨板许可有效
extern volatile uint8_t yaw_home_trigger;       // EP 写 1 触发一次完整回正（含重写零点偏置，模块消费后清 0）
extern volatile float yaw_home_speed;           // 默认 1.5 rad/s，回正目标角推进限速
extern volatile float yaw_home_enc_tol;         // 默认 0.01 rad（约 0.57°），编码器零位到位容差
extern volatile float yaw_home_still_rad_s;     // 默认 0.05 rad/s，判到位转速阈值
extern volatile uint32_t yaw_home_settle_ms;    // 默认 200 ms，到位稳定持续时间
extern volatile uint32_t yaw_home_timeout_ms;   // 默认 5000 ms，单次转动回正超时（超时放弃回正交还正常控制）
extern volatile uint8_t yaw_home_state;         // 观测：0 等上电 1 装载IMU零点偏置 2 回正转动 3 完成/已交权（执行顺序 0→2→1→3）
extern volatile uint8_t yaw_home_fault;         // 观测：0 正常，1 上次回正超时/反馈丢失已放弃交权（仅观测，不锁死电机）

void YawHomeInit(void);
void YawHomeStop(void); // 取消在途回正并丢弃未消费请求，交还正常控制，保留已有故障标志
YawHomeCtrl_e YawHomeStep(uint8_t feedback_ok, float feedback, float rel_enc_rad,
                          float speed_rad_s, uint8_t bench_enable_on, uint8_t home_key_edge,
                          float *target_rad);
