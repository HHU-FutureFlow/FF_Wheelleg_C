#include "yaw_lqr.h"

#include <math.h>

void YawLqr_Init(YawLqrState_t *s)
{
    if (s == 0)
        return;
    s->integral = 0.0f; // 角度误差积分清零
}

void YawLqr_Reset(YawLqrState_t *s)
{
    YawLqr_Init(s);
}

float YawLqr_Calc(YawLqrState_t *s, const YawLqrConfig_t *c,
                  float theta, float omega,
                  float theta_ref, float omega_ref, float alpha_ref,
                  float dt, YawLqrOut_t *out)
{
    if (s == 0 || c == 0)
        return 0.0f;

    /* ---------- 1. 前馈：假设此刻已经在理想状态，该出多少力 ---------- */
    const float tau_ff_alpha = c->J * alpha_ref;  // 惯量前馈 J·α_ref，N·m
    const float tau_ff_visc = c->B * omega_ref;   // 粘性阻尼前馈 B·ω_ref，N·m
    float tau_ff_coul = 0.0f;                     // 库仑摩擦前馈，N·m
    if (c->omega_s > 1e-6f)                       // 平滑速度必须为正，否则 tanh 会除 0
    {
        tau_ff_coul = c->tau_c * tanhf(omega_ref / c->omega_s); // 平滑过的符号函数
    }
    const float tau_ff = tau_ff_alpha + tau_ff_visc + tau_ff_coul; // 前馈合计，N·m

    /* ---------- 2. 反馈：用当前误差把系统拽回参考 ---------- */
    float e_theta = theta - theta_ref; // 角度误差（实测 − 参考），rad
    const float e_omega = omega - omega_ref; // 角速度误差（实测 − 参考），rad/s

    if (c->theta_deadband > 0.0f) // 死区：小误差不纠，避免抖
    {
        if (fabsf(e_theta) <= c->theta_deadband)
            e_theta = 0.0f;
        else
            e_theta = (e_theta > 0.0f) ? (e_theta - c->theta_deadband)
                                       : (e_theta + c->theta_deadband);
    }

    const float tau_p = -c->k_theta * e_theta; // P 项，N·m
    const float tau_d = -c->k_omega * e_omega; // D 项，N·m

    s->integral += e_theta * dt; // 角度误差积分，rad·s
    if (c->i_limit > 0.0f)       // 积分限幅
    {
        if (s->integral > c->i_limit)
            s->integral = c->i_limit;
        else if (s->integral < -c->i_limit)
            s->integral = -c->i_limit;
    }
    const float tau_i = -c->k_i * s->integral; // I 项，N·m

    const float tau = tau_ff + tau_p + tau_d + tau_i; // 本模块最终输出，N·m

    if (out != 0)
    {
        out->e_theta = e_theta;
        out->e_omega = e_omega;
        out->tau_ff_alpha = tau_ff_alpha;
        out->tau_ff_visc = tau_ff_visc;
        out->tau_ff_coul = tau_ff_coul;
        out->tau_ff = tau_ff;
        out->tau_p = tau_p;
        out->tau_d = tau_d;
        out->tau_i = tau_i;
        out->tau = tau;
    }
    return tau;
}
