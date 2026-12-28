#pragma once

/* 云台 yaw 控制器 —— LQR 模块
 *
 * 输出：tau_lqr = 前馈（惯量 + 粘性阻尼 + 库仑摩擦） + 反馈（P + D + 可选 I）
 *
 * 误差约定：e = 实测 − 参考（所以反馈项前面都是负号）。
 * 参考量（theta_ref / omega_ref / alpha_ref）由上层给，单位 rad、rad/s、rad/s^2。
 *
 * 参考数值（南理开源那套）：J=0.039、B=0.30、k_theta=12、k_omega=3.4。
 */

typedef struct
{
    /* ===== 模型常量：自己测出来填 ===== */
    float J;        // 转动惯量，kg·m^2
    float B;        // 等效粘性阻尼，N·m·s/rad
    float tau_c;    // 库仑摩擦幅值，N·m
    float omega_s;  // 库仑摩擦平滑速度，rad/s（tanh 的“拐点”速度，越小越陡）

    /* ===== 反馈增益：先前的调试结果 ===== */
    float k_theta;  // 角度误差增益，N·m/rad
    float k_omega;  // 角速度误差增益，N·m/(rad/s)
    float k_i;      // 角度误差积分增益，N·m/(rad·s)，0=不用积分
    float i_limit;  // 角度误差积分限幅，rad·s，0=不限

    float theta_deadband; // 角度误差死区，rad，0=不用
} YawLqrConfig_t;

typedef struct
{
    float integral; // 角度误差积分，rad·s
} YawLqrState_t;

typedef struct
{
    float e_theta;      // 角度误差（实测 − 参考），rad
    float e_omega;      // 角速度误差（实测 − 参考），rad/s
    float tau_ff_alpha; // 惯量前馈 J·α_ref，N·m
    float tau_ff_visc;  // 粘性阻尼前馈 B·ω_ref，N·m
    float tau_ff_coul;  // 库仑摩擦前馈 τ_c·tanh(ω_ref/ω_s)，N·m
    float tau_ff;       // 前馈合计，N·m
    float tau_p;        // P 项 −Kθ·eθ，N·m
    float tau_d;        // D 项 −Kω·eω，N·m
    float tau_i;        // I 项 −Ki·∫eθ，N·m
    float tau;          // 本模块输出力矩 τ_lqr，N·m
} YawLqrOut_t;

void YawLqr_Init(YawLqrState_t *s);
void YawLqr_Reset(YawLqrState_t *s);

/* 每个控制周期调一次。
 * theta      : 实测角度（世界系/连续角），rad
 * omega      : 实测角速度，rad/s
 * theta_ref  : 参考角度，rad
 * omega_ref  : 参考角速度，rad/s
 * alpha_ref  : 参考角加速度，rad/s^2
 * dt         : 控制周期，s
 * out        : 中间量输出，可为 NULL
 * 返回值     : τ_lqr，N·m
 */
float YawLqr_Calc(YawLqrState_t *s, const YawLqrConfig_t *c,
                  float theta, float omega,
                  float theta_ref, float omega_ref, float alpha_ref,
                  float dt, YawLqrOut_t *out);
