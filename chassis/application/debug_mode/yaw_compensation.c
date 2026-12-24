#include "yaw_compensation.h"
#include <math.h>
#include "speed_leso.h"
#include "target_rate.h"

#if GIMBAL_BENCH
YAW_PARAM uint8_t yaw_vision_vel_ff_enable = 1, yaw_vision_acc_ff_enable = 1;
YAW_PARAM float yaw_vision_vel_gain = 1.16f; // 2026-12-23 双前馈验收 95.59%，速度 1→1.16
YAW_PARAM float yaw_vision_inertia = .0003f; // 0.007→0.0003，经验前馈系数
#endif
YAW_PARAM uint8_t yaw_rate_ff_enable = 1;
// 2026-12-25 鼠标台架实测 0.3 避免大幅转向急停前馈过冲抖动，正式固件仍为 .39f。
YAW_PARAM float yaw_rate_ff_gain = GIMBAL_BENCH ? 0.3f : .39f;
YAW_PARAM float yaw_rate_ff_lpf_hz = GIMBAL_BENCH ? 38.f : 200.f; // 台架失配回退和板内波形共用
YAW_PARAM float yaw_rate_ff_max = GIMBAL_BENCH ? 7.f : 5.f;
volatile float yaw_rate_ff_raw, yaw_rate_ff_filtered, yaw_rate_ff_output;

// 六段匀速数据逐档去均值拟合后等权平均。2026-12-22 EP 快照恢复增益 0.237→0.3，换件后复核相位。
YAW_PARAM float yaw_angle_ff_gain = .3f;
YAW_PARAM float yaw_ff_pos_sin = -.2706f, yaw_ff_pos_cos = .0543f;
YAW_PARAM float yaw_ff_pos_sin2 = -.0585f, yaw_ff_pos_cos2 = -.0058f;
YAW_PARAM float yaw_ff_neg_sin = .1325f, yaw_ff_neg_cos = -.0126f;
YAW_PARAM float yaw_ff_neg_sin2 = .0542f, yaw_ff_neg_cos2 = .0431f;
volatile float yaw_angle_ff_torque;
YAW_PARAM uint8_t yaw_leso_enable = 1;
YAW_PARAM float yaw_leso_b0 = 147.f, yaw_leso_wo = 60.f;
YAW_PARAM float yaw_leso_gain = GIMBAL_BENCH ? .08f : .62f, yaw_leso_torque_max = .5f;
volatile float yaw_leso_disturbance, yaw_leso_torque;

static SpeedLeso observer;
static float net_input;
static uint8_t initialized, last_source;

YAW_PARAM uint8_t yaw_ff_enable = 1;
YAW_PARAM uint8_t yaw_ff_accel_enable = 1;
YAW_PARAM float yaw_ff_g_sin = 0.f;
YAW_PARAM float yaw_ff_g_cos = 0.f;
YAW_PARAM float yaw_ff_friction = GIMBAL_BENCH ? .23f : .27f;
YAW_PARAM float yaw_ff_friction_hi = 0.f;
YAW_PARAM float yaw_ff_friction_lo = 0.f;
YAW_PARAM float yaw_ff_friction_b = 0.f;
YAW_PARAM float yaw_ff_kick_torque = 0.05f;   // 2026-12-21 末次台架 0.2→0.05 N·m，减小换向冲击，换件后待复测
YAW_PARAM float yaw_ff_kick_decay_tau_s = 0.05f;
YAW_PARAM float yaw_ff_velocity = .04f; // 2026-12-22 速度力矩前馈 0.213→0.04
YAW_PARAM float yaw_ff_inertia = GIMBAL_BENCH ? .009f : .04f; // 本地估算路径，区别于视觉惯量
YAW_PARAM float yaw_reverse_torque = 0.f;
YAW_PARAM float yaw_reverse_time_s = 0.05f;
YAW_PARAM float yaw_brake_gain = 0.f;
YAW_PARAM float yaw_brake_extra_max = 0.f;
YAW_PARAM float yaw_zero_damping = 0.f;
volatile float yaw_debug_ff = 0.f;

// 500 Hz，方向记忆跨过零速死区，保证正弦过零也能识别换向。
static float filtered, reverse_left, kick, kick_left;
static int direction, previous;

static TargetRate rate_estimator;
static uint8_t rate_source;

void YawRateFFReset(void)
{
    rate_estimator = (TargetRate){0};
    yaw_rate_ff_raw = yaw_rate_ff_filtered = yaw_rate_ff_output = 0;
}

float YawRateFFUpdate(float target, uint8_t source)
{
    const float gain = yaw_rate_ff_gain;
    if (yaw_rate_ff_enable != 1 || !(gain >= 0 && gain <= 1))
    {
        YawRateFFReset();
        return 0;
    }
    if (source != rate_source)
    {
        YawRateFFReset();
        rate_source = source;
    }
    yaw_rate_ff_filtered = TargetRateUpdate(&rate_estimator, target, .002f,
                                           yaw_rate_ff_lpf_hz, yaw_rate_ff_max);
    yaw_rate_ff_raw = rate_estimator.raw;
    yaw_rate_ff_output = gain * yaw_rate_ff_filtered;
    return yaw_rate_ff_output;
}

float YawAngleFeedforward(float heading, float ref, uint8_t online)
{
    const float gain = yaw_angle_ff_gain;
    yaw_angle_ff_torque = 0;
    if (!yaw_ff_enable || !online || !(gain > 0 && gain <= 1) ||
        !isfinite(heading) || !isfinite(ref) || fabsf(ref) <= .05f)
        return 0;
    const float s = sinf(heading), c = cosf(heading);
    const float s2 = 2.f*s*c, c2 = c*c - s*s;
    const float value = ref > 0 ?
        yaw_ff_pos_sin*s + yaw_ff_pos_cos*c + yaw_ff_pos_sin2*s2 + yaw_ff_pos_cos2*c2 :
        yaw_ff_neg_sin*s + yaw_ff_neg_cos*c + yaw_ff_neg_sin2*s2 + yaw_ff_neg_cos2*c2;
    if (isfinite(value))
        yaw_angle_ff_torque = gain * value;
    return yaw_angle_ff_torque;
}

void YawLesoReset(void)
{
    initialized = 0;
    net_input = yaw_leso_disturbance = yaw_leso_torque = 0;
}

float YawLesoUpdate(float speed, uint8_t source, uint8_t online)
{
    const float b0 = yaw_leso_b0, wo = yaw_leso_wo;
    const float gain = yaw_leso_gain, limit = yaw_leso_torque_max;
    if (!yaw_leso_enable || !online || !isfinite(speed) ||
        !(b0 > 0 && isfinite(b0) && wo > 0 && isfinite(wo)) ||
        !(gain >= 0 && gain <= 1 && limit >= 0 && isfinite(limit)))
    {
        YawLesoReset();
        return 0;
    }
    if (!initialized || source != last_source)
    {
        YawLesoReset();
        observer = (SpeedLeso){speed, 0};
        initialized = 1;
        last_source = source;
        return 0;
    }
    SpeedLesoStep(&observer, speed, net_input, b0, wo, .002f);
    if (!isfinite(observer.disturbance) || !isfinite(observer.speed))
    {
        YawLesoReset();
        return 0;
    }
    yaw_leso_disturbance = observer.disturbance;
    yaw_leso_torque = fmaxf(-limit, fminf(limit, -gain * observer.disturbance));
    return yaw_leso_torque;
}

void YawLesoRecord(float applied, float feedforward)
{
    // 以轴正方向记账。净输入保留 PI 和 LESO 输出，扣除已建模的负载。
    net_input = applied - feedforward;
}

void YawCompReset(void)
{
    filtered = reverse_left = kick = kick_left = 0;
    direction = previous = 0;
    yaw_debug_ff = yaw_angle_ff_torque = 0;
    YawLesoReset();
}

#if GIMBAL_BENCH
float YawComp(float angle, float speed, float ref)
{
    return YawVisionComp(angle, speed, ref, NAN);
}

float YawVisionComp(float angle, float speed, float ref, float acc)
#else
float YawComp(float angle, float speed, float ref)
#endif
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
    {
#if GIMBAL_BENCH
        // 始终推进本地估算器，失配时回退；两种加速度只计入一次。
        const float inertia = yaw_vision_inertia;
        if (yaw_vision_acc_ff_enable == 1 && isfinite(acc) && isfinite(inertia) && inertia >= 0)
            out += inertia * fminf(100, fmaxf(-100, acc));
        else
#endif
            out += yaw_ff_inertia * fminf(100, fmaxf(-100, accel));
    }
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
