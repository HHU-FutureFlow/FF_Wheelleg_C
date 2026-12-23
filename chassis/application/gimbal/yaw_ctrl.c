#include "yaw_ctrl.h"

#include <math.h>

void YawCtrl_Init(YawCtrlState_t *s, float theta0, float omega0)
{
    if (s == 0)
        return;
    YawLqr_Init(&s->lqr);                 // LQR：积分清零
    YawEso_Init(&s->eso, theta0, omega0); // ESO：z1=θ、z2=ω、z3=0
    YawBias_Init(&s->bias);               // bias：偏置、滤波清零
    s->tau_prev = 0.0f;                   // 还没发过力矩，N·m
    s->ready = 0u;                        // 等第一帧反馈再来同步
}

void YawCtrl_Reset(YawCtrlState_t *s, float theta0, float omega0)
{
    YawCtrl_Init(s, theta0, omega0);
}

float YawCtrl_Calc(YawCtrlState_t *s, const YawCtrlConfig_t *c,
                   float theta, float omega,
                   float theta_ref, float omega_ref, float alpha_ref,
                   float tau_meas, float dt, YawCtrlOut_t *out)
{
    YawCtrlOut_t o = {0};

    if (s == 0 || c == 0)
    {
        if (out != 0)
            *out = o;
        return 0.0f;
    }

    /* 首帧（或刚 Reset 完）：只同步状态，不出力 */
    if (!s->ready)
    {
        s->ready = 1u;
        YawEso_Reset(&s->eso, theta, omega); // z1=实测角、z2=实测角速度、z3=0
        YawLqr_Reset(&s->lqr);               // 积分清零
        YawBias_Reset(&s->bias);             // 偏置清零
        s->tau_prev = 0.0f;                  // 上一拍力矩清零
        if (out != 0)
            *out = o;
        return 0.0f;
    }

    /* 1. LQR 力矩：前馈 + P + D + 可选 I（先算，前馈要喂给 ESO） */
    const float tau_lqr = YawLqr_Calc(&s->lqr, &c->lqr, theta, omega,
                                      theta_ref, omega_ref, alpha_ref,
                                      dt, &o.lqr);

    /* 2. ESO 更新：u 用上一拍真正发出去的力矩 − 前馈（u_prev − tau_ff）
     * 前馈已按模型直接补了，ESO 只估没建模的残余（弹簧、摩擦、偏置），
     * 不给它重复估、也就不会被它抵消。 */
    YawEso_Update(&s->eso, &c->eso, theta, s->tau_prev - o.lqr.tau_ff, dt);

    /* 3. ESO 补偿：τ_eso = −k_eso·J·z3 */
    float tau_eso = YawEso_CompTorque(&s->eso, c->lqr.J, c->k_eso);
    if (c->tau_eso_limit > 0.0f) // 限幅（0=不限）
    {
        if (tau_eso > c->tau_eso_limit)
            tau_eso = c->tau_eso_limit;
        else if (tau_eso < -c->tau_eso_limit)
            tau_eso = -c->tau_eso_limit;
    }

    /* 4. bias：拿“不含 bias 的指令”和“电机反馈力矩”的差做慢积分 */
    const float tau_no_bias = tau_lqr + tau_eso; // 不含 bias 的合力矩，N·m
    const float tau_bias = YawBias_Update(&s->bias, &c->bias,
                                          tau_no_bias, tau_meas, dt);

    /* 5. 合计 + 总限幅 */
    float tau = tau_no_bias + tau_bias; // 最终指令，N·m
    if (c->tau_max > 0.0f)
    {
        if (tau > c->tau_max)
            tau = c->tau_max;
        else if (tau < -c->tau_max)
            tau = -c->tau_max;
    }
    if (!isfinite(tau)) // 出 NaN/Inf 就归零，别把电机带飞
        tau = 0.0f;

    /* 6. 记下来，作为下一拍 ESO 的 u */
    s->tau_prev = tau;

    o.z1 = s->eso.z1;   // ESO 估计角度，rad
    o.z2 = s->eso.z2;   // ESO 估计角速度，rad/s
    o.z3 = s->eso.z3;   // ESO 估计扰动，rad/s^2
    o.tau_eso = tau_eso;   // ESO 补偿力矩，N·m
    o.tau_bias = tau_bias; // bias 偏置力矩，N·m
    o.tau_cmd = tau;       // 最终输出力矩，N·m

    if (out != 0)
        *out = o;
    return tau;
}
