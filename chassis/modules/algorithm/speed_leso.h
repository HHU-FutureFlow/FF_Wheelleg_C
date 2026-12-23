#pragma once
#include <math.h>

// 单轴速度 LESO。输入上周期净力矩 N·m，扰动状态为等效外力矩 N·m。
// 调用者负责首帧以实测速度初始化、校验参数及断链复位。
typedef struct {
    float speed, disturbance;
} SpeedLeso;

static inline void SpeedLesoStep(SpeedLeso *s, float rate, float input,
                                 float b0, float wo, float dt)
{
    // 先预测再校正，离散误差双极点 exp(-wo*dt)。
    const float p = expf(-wo * dt);
    const float prediction = s->speed + dt * b0 * (input + s->disturbance);
    const float error = rate - prediction;
    s->speed = prediction + (1.f - p * p) * error;
    s->disturbance += (1.f - p) * (1.f - p) * error / (dt * b0);
}
