#pragma once

/* 云台 yaw 控制器 —— 总装：把 LQR、ESO、bias 三个模块串起来
 *
 * 一个控制周期的顺序：
 *   1. LQR 算力矩（前馈 + P + D + 可选 I）
 *   2. ESO 更新：u 用上一拍真正发出去的力矩 − 前馈（u_prev − tau_ff）
 *      → 前馈已直接补上，ESO 只估没建模的残余（弹簧、摩擦、偏置）
 *   3. ESO 补偿：τ_eso = −k_eso·J·z3（可限幅）
 *   4. 合计（τ_lqr + τ_eso）送给 bias 做积分 → τ_bias
 *   5. τ_cmd = τ_lqr + τ_eso + τ_bias，总限幅
 */

#include <stdint.h>

#include "yaw_lqr.h"
#include "yaw_eso.h"
#include "yaw_bias.h"

typedef struct
{
    YawLqrConfig_t lqr;  // LQR 模块配置
    YawEsoConfig_t eso;  // ESO 模块配置
    YawBiasConfig_t bias; // bias 模块配置

    float k_eso;         // ESO 补偿增益（0=不补，1=全补）
    float tau_eso_limit; // ESO 补偿力矩限幅，N·m（0=不限）
    float tau_max;       // 最终总力矩限幅，N·m（0=不限）
} YawCtrlConfig_t;

typedef struct
{
    YawLqrState_t lqr;   // LQR：积分状态
    YawEsoState_t eso;   // ESO：z1/z2/z3
    YawBiasState_t bias; // bias：偏置力矩 + 测量力矩滤波
    float tau_prev;      // 上一拍真正下发的力矩，N·m（喂下一拍 ESO 的 u）
    uint8_t ready;       // 0=还没拿到第一帧反馈（首帧只同步不出力）
} YawCtrlState_t;

typedef struct
{
    YawLqrOut_t lqr;     // LQR 模块全部中间量
    float z1;            // ESO 估计角度，rad
    float z2;            // ESO 估计角速度，rad/s
    float z3;            // ESO 估计扰动（角加速度），rad/s^2
    float tau_eso;       // ESO 补偿力矩（含 k_eso 与限幅），N·m
    float tau_bias;      // bias 偏置力矩，N·m
    float tau_cmd;       // 最终输出力矩（含总限幅），N·m
} YawCtrlOut_t;

/* 上电初始化（theta0/omega0 用当前实测值） */
void YawCtrl_Init(YawCtrlState_t *s, float theta0, float omega0);
void YawCtrl_Reset(YawCtrlState_t *s, float theta0, float omega0);

/* 每个控制周期调一次。
 * theta / omega         : 实测角度 rad、角速度 rad/s
 * theta_ref/omega_ref/alpha_ref : 参考角度、角速度、角加速度
 * tau_meas              : 电机反馈力矩，N·m
 * dt                    : 控制周期，s
 * out                   : 全部中间量，可为 NULL
 * 返回值                : τ_cmd，N·m
 */
float YawCtrl_Calc(YawCtrlState_t *s, const YawCtrlConfig_t *c,
                   float theta, float omega,
                   float theta_ref, float omega_ref, float alpha_ref,
                   float tau_meas, float dt, YawCtrlOut_t *out);
