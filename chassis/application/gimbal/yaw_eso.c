#include "yaw_eso.h"

void YawEso_Init(YawEsoState_t *s, float theta0, float omega0)
{
    if (s == 0)
        return;
    s->z1 = theta0; // 估计角度：直接用实测角度
    s->z2 = omega0; // 估计角速度：直接用实测角速度
    s->z3 = 0.0f;   // 估计扰动：偏差置 0
}

void YawEso_Reset(YawEsoState_t *s, float theta0, float omega0)
{
    YawEso_Init(s, theta0, omega0);
}

void YawEso_Update(YawEsoState_t *s, const YawEsoConfig_t *c,
                   float theta_meas, float u_prev, float dt)
{
    if (s == 0 || c == 0)
        return;
    if (c->w0 <= 0.0f || c->J <= 1e-6f) // 带宽或惯量非法就跳过，避免除 0
        return;

    const float w0 = c->w0;                    // 观测器带宽，rad/s
    const float damping = c->B / c->J;         // 阻尼系数 B/J，1/s（0=无阻尼）
    /* β 按带阻尼的极点配置：−ω0 与 −(damping+ω0) 二重
     * damping=0 时退化为三重 −ω0（β1=3ω0, β2=3ω0², β3=ω0³） */
    const float beta1 = damping + 3.0f * w0;                    // 角度修正增益，1/s
    const float beta2 = damping * w0 + 3.0f * w0 * w0;          // 角速度修正增益，1/s^2
    const float beta3 = w0 * (damping + w0) * (damping + w0);   // 扰动修正增益，1/s^3
    const float b0 = 1.0f / c->J;              // 力矩 → 角加速度，1/(kg·m^2)

    const float e = theta_meas - s->z1;        // 观测误差（真实 − 估计角度），rad

    const float dz1 = s->z2 + beta1 * e;       // 估计角度变化率，rad/s
    const float dz2 = -damping * s->z2         // 阻尼拖后腿
                      + b0 * u_prev            // 上一拍力矩产生的加速度
                      + s->z3                  // 估计扰动
                      + beta2 * e;             // 用观测误差修正
    const float dz3 = beta3 * e;               // 扰动累积：长期偏就攒起来

    s->z1 += dt * dz1; // 更新估计角度，rad
    s->z2 += dt * dz2; // 更新估计角速度，rad/s
    s->z3 += dt * dz3; // 更新估计扰动，rad/s^2
}

float YawEso_CompTorque(const YawEsoState_t *s, float J, float k_eso)
{
    if (s == 0)
        return 0.0f;
    return -k_eso * J * s->z3; // 扰动是角加速度，乘 J 变回力矩并反号补偿，N·m
}
