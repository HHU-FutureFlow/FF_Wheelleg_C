#pragma once

/* 云台 yaw 控制器 —— bias 模块（力矩偏置补偿）
 *
 * 作用：把“我们要求电机出的力矩”和“电机自己反馈的力矩”之间的固定偏差补平。
 * 用缓慢积分实现：τ_bias += ki·(τ_cmd − τ_meas)·dt，再限幅。
 *
 * 补的是：力矩标定误差、比例误差、零偏、死区这类固定偏差。
 * 它不看角度误差（那是 LQR 里 I 项的事）。
 */

typedef struct
{
    float ki;              // 偏置积分增益，1/s
    float limit;           // 偏置力矩限幅，N·m
    float tau_meas_alpha;  // 测量力矩低通系数 0~1（1=不滤波）
} YawBiasConfig_t;

typedef struct
{
    float tau;         // 偏置力矩，N·m
    float tau_meas_f;  // 低通后的测量力矩，N·m
} YawBiasState_t;

void YawBias_Init(YawBiasState_t *s);
void YawBias_Reset(YawBiasState_t *s);

/* 每个控制周期调一次。
 * tau_cmd  : 本拍准备下发的力矩（不含 bias），N·m
 * tau_meas : 电机反馈回来的实际力矩，N·m
 * dt       : 控制周期，s
 * 返回值   : τ_bias，N·m
 */
float YawBias_Update(YawBiasState_t *s, const YawBiasConfig_t *c,
                     float tau_cmd, float tau_meas, float dt);
