#include "yaw_bias.h"

void YawBias_Init(YawBiasState_t *s)
{
    if (s == 0)
        return;
    s->tau = 0.0f;        // 偏置力矩清零，N·m
    s->tau_meas_f = 0.0f; // 测量力矩滤波值清零，N·m
}

void YawBias_Reset(YawBiasState_t *s)
{
    YawBias_Init(s);
}

float YawBias_Update(YawBiasState_t *s, const YawBiasConfig_t *c,
                     float tau_cmd, float tau_meas, float dt)
{
    if (s == 0 || c == 0)
        return 0.0f;

    float alpha = c->tau_meas_alpha; // 测量力矩低通系数
    if (alpha < 0.0f)
        alpha = 0.0f;
    else if (alpha > 1.0f)
        alpha = 1.0f;

    s->tau_meas_f += alpha * (tau_meas - s->tau_meas_f); // 低通后的实测力矩，N·m

    const float err = tau_cmd - s->tau_meas_f; // 指令 − 反馈，N·m
    s->tau += c->ki * err * dt;                // 偏置力矩累积，N·m

    if (c->limit > 0.0f) // 限幅
    {
        if (s->tau > c->limit)
            s->tau = c->limit;
        else if (s->tau < -c->limit)
            s->tau = -c->limit;
    }
    return s->tau;
}
