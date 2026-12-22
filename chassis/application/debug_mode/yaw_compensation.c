#include "yaw_compensation.h"
#include <math.h>

volatile uint8_t yaw_ff_enable = 1;
volatile uint8_t yaw_ff_accel_enable = 1;
volatile float yaw_ff_g_sin = 0.f;
volatile float yaw_ff_g_cos = 0.f;
volatile float yaw_ff_friction = 0.33f;      // 台架标定 2026-12-21：恒定摩擦补偿，治 stick-slip 与稳态差
volatile float yaw_ff_friction_hi = 0.f;
volatile float yaw_ff_friction_lo = 0.f;
volatile float yaw_ff_friction_b = 0.f;
volatile float yaw_ff_kick_torque = 0.05f;   // 2026-12-21 末次台架 0.2→0.05 N·m，减小换向冲击，换件后待复测
volatile float yaw_ff_kick_decay_tau_s = 0.05f;
volatile float yaw_ff_velocity = 0.f;
volatile float yaw_ff_inertia = 0.f;
volatile float yaw_reverse_torque = 0.f;
volatile float yaw_reverse_time_s = 0.05f;
volatile float yaw_brake_gain = 0.f;
volatile float yaw_brake_extra_max = 0.f;
volatile float yaw_zero_damping = 0.f;
volatile float yaw_debug_ff = 0.f;

// 500 Hz，方向记忆跨过零速死区，保证正弦过零也能识别换向。
static float filtered, reverse_left, kick, kick_left;
static int direction, previous;

void YawCompReset(void)
{
    filtered = reverse_left = kick = kick_left = 0;
    direction = previous = 0;
    yaw_debug_ff = 0;
}

float YawComp(float angle, float speed, float ref)
{
    if (!yaw_ff_enable)
    {
        YawCompReset();
        return 0;
    }
    const float dt = 0.002f;
    const int dir = (ref > 0.05f) - (ref < -0.05f);
    float out = yaw_ff_g_sin * sinf(angle) + yaw_ff_g_cos * cosf(angle)
              + yaw_ff_velocity * ref;
    float accel = (ref - filtered) / (0.03f + dt);
    filtered += dt * accel;
    if (yaw_ff_accel_enable)
        out += yaw_ff_inertia * fminf(100, fmaxf(-100, accel));
    if (dir)
    {
        if (dir != previous)
        {
            kick = 1;
            kick_left = 0.5f;
            reverse_left = direction == -dir ? yaw_reverse_time_s : 0;
        }
        direction = dir;
        if (dir * speed > 0.03f || kick_left <= 0)
            kick *= fmaxf(0, yaw_ff_kick_decay_tau_s) / (dt + fmaxf(0, yaw_ff_kick_decay_tau_s));
        kick_left -= dt;
        const float friction = yaw_ff_friction + fmaxf(yaw_ff_friction_lo,
            yaw_ff_friction_hi + yaw_ff_friction_b * fabsf(speed));
        out += dir * (friction + kick * yaw_ff_kick_torque);
        if (reverse_left > 0)
        {
            out += dir * yaw_reverse_torque;
            reverse_left -= dt;
        }
    }
    else
        out -= yaw_zero_damping * speed;
    previous = dir;
    // 只对沿当前运动方向的超速分量制动，额外限幅为 0 时使用轴总限幅。
    if (speed * (speed - ref) > 0)
    {
        float extra = yaw_brake_gain * (speed - ref);
        if (yaw_brake_extra_max > 0)
            extra = fmaxf(-yaw_brake_extra_max, fminf(yaw_brake_extra_max, extra));
        out -= extra;
    }
    return out;
}
