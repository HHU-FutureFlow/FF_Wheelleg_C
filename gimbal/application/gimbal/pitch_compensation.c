#include "pitch_compensation.h"
#include <math.h>

PITCH_PARAM uint8_t pitch_ff_enable = 1;
PITCH_PARAM uint8_t pitch_ff_accel_enable = 1;
// 2026-12-25 双前馈 0/0→1.09/0.0118，重力系数 +0.11/+0.11→-0.10/-0.26。
// 配合双环新参数，2 s、±0.51 rad 正弦两轮 P95 均为 0.54°。上仰为正。
PITCH_PARAM float pitch_rate_ff_gain = 1.09f;
PITCH_PARAM float pitch_target_inertia = 0.0118f;
PITCH_PARAM float pitch_ff_g_sin = -0.10f;
PITCH_PARAM float pitch_ff_g_cos = -0.26f;
PITCH_PARAM float pitch_ff_friction = 0.255f;
PITCH_PARAM float pitch_ff_friction_hi = 0.f;
PITCH_PARAM float pitch_ff_friction_lo = 0.f;
PITCH_PARAM float pitch_ff_friction_b = 0.f;
PITCH_PARAM float pitch_ff_kick_torque = 0.f;
PITCH_PARAM float pitch_ff_kick_decay_tau_s = 0.05f;
PITCH_PARAM float pitch_ff_velocity = 0.f;
PITCH_PARAM float pitch_ff_inertia = 0.f;
PITCH_PARAM float pitch_reverse_torque = 0.f;
PITCH_PARAM float pitch_reverse_time_s = 0.05f;
PITCH_PARAM float pitch_brake_gain = 0.f;
PITCH_PARAM float pitch_brake_extra_max = 0.f;
PITCH_PARAM float pitch_zero_damping = 0.f;
volatile float pitch_debug_ff = 0.f;

// 500 Hz，方向记忆跨过零速死区，保证正弦过零也能识别换向。
static float filtered, reverse_left, kick, kick_left;
static int direction, previous;

void PitchCompReset(void)
{
    filtered = reverse_left = kick = kick_left = 0;
    direction = previous = 0;
    pitch_debug_ff = 0;
}

float PitchRateFF(float ref, float target_rate, float max_speed)
{
    const float gain = pitch_rate_ff_gain;
    if (!isfinite(target_rate) || !isfinite(gain) || gain <= 0.f)
        return ref;
    return fmaxf(-max_speed, fminf(max_speed, ref + gain * target_rate));
}

float PitchComp(float angle, float speed, float ref, float target_acc)
{
    if (!pitch_ff_enable)
    {
        PitchCompReset();
        return 0;
    }
    const float dt = 0.002f;
    const int dir = (ref > 0.05f) - (ref < -0.05f);
    float out = pitch_ff_g_sin * sinf(angle) + pitch_ff_g_cos * cosf(angle)
              + pitch_ff_velocity * ref;
    float accel = (ref - filtered) / (0.03f + dt);
    filtered += dt * accel;
    if (pitch_ff_accel_enable)
    {
        float inertia = pitch_ff_inertia;
        // 同一拍只选一条惯量补偿路径。失帧时估算器仍有连续的参考速度历史。
        const float target_j = pitch_target_inertia;
        if (isfinite(target_acc) && isfinite(target_j) && target_j > 0.f)
        {
            inertia = target_j;
            accel = target_acc;
        }
        out += inertia * fminf(100, fmaxf(-100, accel));
    }
    if (dir)
    {
        if (dir != previous)
        {
            kick = 1;
            kick_left = 0.5f;
            reverse_left = direction == -dir ? pitch_reverse_time_s : 0;
        }
        direction = dir;
        if (dir * speed > 0.03f || kick_left <= 0)
            kick *= fmaxf(0, pitch_ff_kick_decay_tau_s) / (dt + fmaxf(0, pitch_ff_kick_decay_tau_s));
        kick_left -= dt;
        const float friction = pitch_ff_friction + fmaxf(pitch_ff_friction_lo,
            pitch_ff_friction_hi + pitch_ff_friction_b * fabsf(speed));
        out += dir * (friction + kick * pitch_ff_kick_torque);
        if (reverse_left > 0)
        {
            out += dir * pitch_reverse_torque;
            reverse_left -= dt;
        }
    }
    else
        out -= pitch_zero_damping * speed;
    previous = dir;
    // 只对沿当前运动方向的超速分量制动，额外限幅为 0 时使用轴总限幅。
    if (speed * (speed - ref) > 0)
    {
        float extra = pitch_brake_gain * (speed - ref);
        if (pitch_brake_extra_max > 0)
            extra = fmaxf(-pitch_brake_extra_max, fminf(pitch_brake_extra_max, extra));
        out -= extra;
    }
    return out;
}
