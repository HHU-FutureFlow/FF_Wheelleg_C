#include "pitch_filter.h"
#include "gimbal_pitch.h"
#include <math.h>

#define PITCH_VEL_FILTER_TAU_S 0.002f          // 速度反馈低通时间常数，s（0.005→0.002：18 Hz 上相位落后 30°→13°）
static float pitch_vel_f;                      // 滤波后的速度反馈，rad/s，上正
volatile float pitch_debug_velocity_f;         // 调试用：滤波后速度反馈，rad/s

/* 47 Hz 陷波：Kp 提到 1.2 后三档都在 46~49 Hz 起振（轴系共振被延迟放大）。
 * 只压这一条；对 8/16/23.5 Hz 纹波几乎不动（|H|≥0.99，相位 ≤9°）。 */
PITCH_PARAM uint8_t pitch_notch_enable = 1;       // 1=速度反馈过陷波，0=旁路
PITCH_PARAM float pitch_notch_f0_hz = 47.0f;      // 陷波中心频率，Hz
PITCH_PARAM float pitch_notch_q = 4.0f;           // 陷波 Q，越大越窄
static float pitch_notch_b0, pitch_notch_b1, pitch_notch_b2; // 分子系数（a0 已归一）
static float pitch_notch_a1, pitch_notch_a2;                 // 分母系数（a0 已归一）
static float pitch_notch_x1, pitch_notch_x2;                 // 输入历史
static float pitch_notch_y1, pitch_notch_y2;                 // 输出历史
volatile float pitch_debug_velocity_pid;      // 调试用：送进 PID 的速度（过陷波后），rad/s
static float PitchNotch(float x)              // 二阶陷波（RBJ，fs=500 Hz）
{
    if (!pitch_notch_enable)
    {
        pitch_notch_x1 = pitch_notch_x2 = x;
        pitch_notch_y1 = pitch_notch_y2 = x;
        return x;
    }
    const float y = pitch_notch_b0 * x + pitch_notch_b1 * pitch_notch_x1 + pitch_notch_b2 * pitch_notch_x2
                    - pitch_notch_a1 * pitch_notch_y1 - pitch_notch_a2 * pitch_notch_y2;
    pitch_notch_x2 = pitch_notch_x1;
    pitch_notch_x1 = x;
    pitch_notch_y2 = pitch_notch_y1;
    pitch_notch_y1 = y;
    return y;
}

void PitchFilterInit(void)
{
    /* 速度反馈陷波（47 Hz）系数：按 500 Hz 采样一次算好 */
    {
        const float w0 = 2.0f * 3.14159265f * pitch_notch_f0_hz / 500.0f;
        const float alpha = sinf(w0) / (2.0f * pitch_notch_q);
        const float a0 = 1.0f + alpha;
        pitch_notch_b0 = 1.0f / a0;
        pitch_notch_b1 = -2.0f * cosf(w0) / a0;
        pitch_notch_b2 = 1.0f / a0;
        pitch_notch_a1 = -2.0f * cosf(w0) / a0;
        pitch_notch_a2 = (1.0f - alpha) / a0;
    }
}

void PitchFilterReset(void)
{
    pitch_vel_f = 0;
    pitch_debug_velocity_f = pitch_debug_velocity_pid = 0;
    pitch_notch_x1 = pitch_notch_x2 = pitch_notch_y1 = pitch_notch_y2 = 0;
}

void PitchFilterPrime(float velocity)
{
    pitch_vel_f = velocity;
    pitch_notch_x1 = pitch_notch_x2 = velocity;
    pitch_notch_y1 = pitch_notch_y2 = velocity;
}

float PitchFilter(float velocity)
{
    const float kv = 0.002f / (0.002f + PITCH_VEL_FILTER_TAU_S);
    pitch_vel_f += kv * (velocity - pitch_vel_f); // 速度反馈低通，抑制量化噪声
    pitch_debug_velocity_f = pitch_vel_f;
    const float vel_pid = PitchNotch(pitch_vel_f); // 送进 PID 的速度：过 47 Hz 陷波
    pitch_debug_velocity_pid = vel_pid;
    return vel_pid;
}
