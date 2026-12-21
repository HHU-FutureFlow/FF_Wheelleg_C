#include "robot_def.h"
#if !GIMBAL_BENCH
#include "pitch_feedforward.h"
#include "gimbal_pitch.h"
#include "bsp_dwt.h"
#include <math.h>

/* 前馈补偿：重力矩 + 摩擦 + 惯量，系数来自斜坡/惯量实测。 */
volatile uint8_t pitch_ff_enable = 1;          // 1=开启前馈，0=关闭（用于对比）
volatile uint8_t pitch_ff_accel_enable = 1;    // 1=开启加速度（惯量）前馈
volatile float pitch_ff_g_sin = -0.12f;        // 重力前馈 sin 系数，N·m（双方向拟合 2026-12-19：上仰/下俯 0.2 rad/s）
volatile float pitch_ff_g_cos = 0.109f;        // 重力前馈 cos 系数，N·m（2026-12-19 斜坡标定：angle≈0 处重力 0.1088）
volatile float pitch_ff_gravity_max = 0.19f;   // 重力前馈幅值，N·m（刹车距离估算用最坏情况）
volatile float pitch_ff_friction = 0.28f;      // 摩擦前馈常数，N·m（刹车距离估算与兜底用；2026-12-19 匀速实测 0.2 rad/s 处 0.28）
volatile float pitch_ff_friction_hi = 0.285f;  // 摩擦前馈曲线：零速拦截，N·m（实测 0.2→0.294，0.4→0.302，0.6→0.312，几乎平）
volatile float pitch_ff_friction_b = 0.045f;   // 摩擦前馈曲线：斜率，N·m/(rad/s)（0.4 速度区间只涨 0.018）
volatile float pitch_ff_friction_lo = 0.285f;  // 摩擦前馈曲线：下限，N·m
volatile float pitch_ff_kick_torque = 0.03f;   // 起步补的静摩擦差 = 静摩擦 0.31 − 动摩擦 0.28，N·m（没动时给，动起来衰减）
volatile float pitch_ff_kick_decay_tau_s = 0.05f; // 动起来后静摩擦差回落的时间常数，s（硬切会在切换点抖一下）
#define PITCH_FF_KICK_DONE_V 0.03f             // 认为“已经起来了”的速度阈值，rad/s（静止噪声只有 0.0073）
#define PITCH_FF_KICK_TIMEOUT_MS 500u          // 起步突跳最长时间，ms，防卡死
static uint8_t pitch_ff_kick_active;           // 1=正在起步突跳（还没动）
static float pitch_ff_kick;                    // 突跳力矩，N·m，带符号（上正）
static float pitch_ff_ref_prev;                // 上一拍的速度目标，rad/s（用来判断“起步”和“反向”）
static uint32_t pitch_ff_kick_t0_ms;           // 本次突跳开始时刻，ms
volatile float pitch_ff_inertia = 0.0118f;     // 转动惯量，kg·m²（实测 5 组均值 0.0118）
volatile float pitch_debug_ff;                 // 当前前馈总力矩，N·m
#define PITCH_FF_SPEED_DEADBAND 0.05f          // 速度死区：小于此值不加摩擦前馈，rad/s
#define PITCH_FF_ALPHA_TAU_S 0.03f             // 速度目标低通时间常数，s
#define PITCH_FF_ALPHA_MAX 100.0f              // 参考角加速度限幅，rad/s²
static float pitch_ff_speed_f;                 // 滤波后的速度目标，rad/s
static float pitch_ff_speed_prev;              // 上一拍滤波后的速度目标，rad/s


void PitchFeedforwardReset(void)
{
    pitch_ff_speed_f = pitch_ff_speed_prev = 0;
    pitch_ff_kick_active = 0;
    pitch_ff_ref_prev = pitch_ff_kick = 0;
}

float PitchFeedforward(float angle, float velocity, float speed_ref)
{
    float ff_torque = 0.0f; // 归一化前馈力矩，上正，N·m
    if (pitch_ff_enable)
    {
        ff_torque += pitch_ff_g_sin * sinf(angle) + pitch_ff_g_cos * cosf(angle); // 重力补偿（拟合曲线）
        // 摩擦前馈跟速度走（实测 0.2→0.27，0.4→0.31，随速度上升，斜率 +0.20）。
        // 喂它未滤波的原始速度 velocity：滤波会让速度项落后。
        if (speed_ref > PITCH_FF_SPEED_DEADBAND || speed_ref < -PITCH_FF_SPEED_DEADBAND)
        {
            float f_fric = pitch_ff_friction_hi + pitch_ff_friction_b * fabsf(velocity); // 当前速度下的摩擦前馈，N·m
            if (f_fric < pitch_ff_friction_lo)
                f_fric = pitch_ff_friction_lo;                                      // 下限
            ff_torque += (speed_ref > 0.0f) ? f_fric : -f_fric;
        }
        // 起步突跳：目标速度刚从死区里起来（或反向）时，一直给额外力矩，直到速度真的起来再立刻收掉。
        // 只用“目标起步”和“有没有动”两个二值判断，不跟着速度连续调摩擦，所以不会变负阻尼。
        {
            const uint32_t now_ms = (uint32_t)DWT_GetTimeline_ms();
            if (fabsf(speed_ref) <= PITCH_FF_SPEED_DEADBAND)
            {
                pitch_ff_kick_active = 0; // 目标回到 0，收掉
                pitch_ff_kick = 0.0f;
            }
            else if (fabsf(pitch_ff_ref_prev) <= PITCH_FF_SPEED_DEADBAND ||
                     speed_ref * pitch_ff_ref_prev < 0.0f)
            {
                pitch_ff_kick_active = 1; // 起步/反向，开始给
                pitch_ff_kick_t0_ms = now_ms;
                pitch_ff_kick = (speed_ref > 0.0f ? 1.0f : -1.0f) * pitch_ff_kick_torque;
            }
            else if (pitch_ff_kick_active)
            {
                const uint8_t moved = fabsf(pitch_debug_velocity_f) > PITCH_FF_KICK_DONE_V; // 速度真的起来了
                const uint8_t timeout = (now_ms - pitch_ff_kick_t0_ms) >= PITCH_FF_KICK_TIMEOUT_MS;
                if (moved || timeout)
                    pitch_ff_kick_active = 0; // 起来了：进入下面的衰减，不硬切
            }
            else
            {
                // 动起来后：静摩擦差按时间常数衰减到 0（硬切会在切换点抖一下）
                pitch_ff_kick *= 0.002f / (0.002f + pitch_ff_kick_decay_tau_s);
                if (fabsf(pitch_ff_kick) < 1e-4f)
                    pitch_ff_kick = 0.0f;
            }
            pitch_ff_ref_prev = speed_ref;
            ff_torque += pitch_ff_kick;
        }
        if (pitch_ff_accel_enable)
        {
            const float k = 0.002f / (0.002f + PITCH_FF_ALPHA_TAU_S);
            pitch_ff_speed_f += k * (speed_ref - pitch_ff_speed_f);
            float alpha_ref = (pitch_ff_speed_f - pitch_ff_speed_prev) / 0.002f; // 参考角加速度，rad/s²
            pitch_ff_speed_prev = pitch_ff_speed_f;
            if (alpha_ref > PITCH_FF_ALPHA_MAX)
                alpha_ref = PITCH_FF_ALPHA_MAX;
            else if (alpha_ref < -PITCH_FF_ALPHA_MAX)
                alpha_ref = -PITCH_FF_ALPHA_MAX;
            ff_torque += pitch_ff_inertia * alpha_ref;
        }
    }
    return ff_torque;
}

#endif
