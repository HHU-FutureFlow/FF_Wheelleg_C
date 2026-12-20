#include "gimbal_pitch.h"
#include "pitch_ident.h"
#include "bsp_dwt.h"
#include <math.h>
/* 力矩斜坡测量：自动做 3 组，每组缓慢向上加到刚动、再向下加到刚动。 */
volatile uint8_t pitch_ramp_test = 0;          // 1=运行力矩斜坡测量，0=关闭
volatile float pitch_ramp_up_last;             // 最近一次向上脱离力矩，N·m
volatile float pitch_ramp_down_last;           // 最近一次向下脱离力矩，N·m
volatile float pitch_ramp_up_avg;              // 向上脱离力矩平均值，N·m
volatile float pitch_ramp_down_avg;            // 向下脱离力矩平均值，N·m
volatile float pitch_ramp_gravity;             // 估计重力矩，N·m
volatile float pitch_ramp_friction;            // 估计静摩擦力矩，N·m
volatile uint8_t pitch_ramp_group;             // 当前组号 1..3
volatile uint8_t pitch_ramp_done;              // 3 组完成=1
volatile uint8_t pitch_ramp_up_fail_last;      // 最近一次向上测到力矩上限仍未动=1（不计入平均）
volatile uint8_t pitch_ramp_down_fail_last;    // 最近一次向下测到力矩上限仍未动=1（不计入平均）
#define PITCH_RAMP_GROUPS 3u                   // 5→3 组，缩短测试时长（单组~7 s）
#define PITCH_RAMP_START_DELAY_MS 8000u        // 开始测量前等待时间，ms（留时间点开始采样）
#define PITCH_RAMP_RATE 0.2f                   // 斜坡力矩速率，N·m/s（0.1→0.2，加快到总时~22s）
#define PITCH_RAMP_MOVE_THRESHOLD 0.05f        // 判定开始转动的角度变化，rad（0.02→0.05）
#define PITCH_RAMP_CONFIRM_TICKS 10u           // 角度变化需连续满足的控制周期数（2ms×10=20ms）
#define PITCH_RAMP_SETTLE_MS 600u              // 换向前等待停稳时间，ms

/* 转动惯量测量：等 8s 后向上施加恒定力矩，测角加速度 α，J=(T−重力−摩擦)/α。 */
volatile uint8_t pitch_inertia_test = 0;        // 1=运行转动惯量测量，0=关闭
volatile float pitch_inertia_torque = 0.7f;     // 恒定测试力矩，N·m（向上，1.0→0.7 验证线性）
volatile uint8_t pitch_inertia_hold = 0;        // 1=到达 v1 后继续出力至保护条件，0=自动卸力
volatile float pitch_inertia_v0 = 0.1f;         // 开始计时的速度，rad/s（0.2→0.1）
volatile float pitch_inertia_v1 = 1.5f;         // 结束计时的速度，rad/s（0.8→1.5，拉长计时区间减量化误差）
volatile float pitch_inertia_gravity = 0.165f;  // 已知重力矩，N·m（斜坡实测）
volatile float pitch_inertia_friction = 0.105f; // 动摩擦，N·m（由 1.0/0.7 N·m 两组反解，不是静摩擦 0.293）
volatile float pitch_inertia_alpha;             // 测得的角加速度，rad/s²
volatile float pitch_inertia_j;                 // 最近一次测得的转动惯量，kg·m²
volatile float pitch_inertia_j_avg;             // 5 组平均转动惯量，kg·m²
volatile uint8_t pitch_inertia_group;           // 当前组号 1..5
volatile uint8_t pitch_inertia_done;            // 测完=1
#define PITCH_INERTIA_GROUPS 5u                // 自动测量组数
#define PITCH_INERTIA_START_DELAY_MS 8000u     // 开始前等待时间，ms（留时间点采样）
#define PITCH_INERTIA_SETTLE_MS 800u          // 每组后零力矩等待时间，ms
#define PITCH_INERTIA_TIMEOUT_MS 3000u         // 最大施加力矩时间，ms
#define PITCH_INERTIA_MAX_TRAVEL 0.35f         // 允许移动的最大角度，rad
#define PITCH_INERTIA_MAX_SPEED 3.0f           // 允许最大速度，rad/s

typedef enum
{
    PITCH_INERTIA_IDLE = 0,
    PITCH_INERTIA_WAIT,
    PITCH_INERTIA_PUSH,
    PITCH_INERTIA_SETTLE,
    PITCH_INERTIA_DONE,
} PitchInertiaState_e;
static PitchInertiaState_e pitch_inertia_state; // 惯量测量状态机
static uint32_t pitch_inertia_start_ms;         // 进入等待的时间，ms
static uint32_t pitch_inertia_push_ms;          // 开始施加力矩的时间，ms
static uint32_t pitch_inertia_t0_ms;            // 速度到达 v0 的时间，ms
static uint32_t pitch_inertia_t1_ms;            // 速度到达 v1 的时间，ms
static uint32_t pitch_inertia_settle_ms;        // 每组结束零力矩等待开始时间，ms
static float pitch_inertia_start_angle;         // 施加力矩时的起始角度，rad
static uint8_t pitch_inertia_t0_valid;          // 已记录 t0 标志
static uint8_t pitch_inertia_done_cnt;          // 已完成的组数
static float pitch_inertia_j_sum;               // 转动惯量累计和
static uint8_t pitch_inertia_j_cnt;             // 有效测量组数
static uint8_t pitch_inertia_measured;          // 本组已记录 α/J（hold 时避免重复）

typedef enum
{
    PITCH_RAMP_IDLE = 0,
    PITCH_RAMP_WAIT,
    PITCH_RAMP_UP,
    PITCH_RAMP_UP_PAUSE,
    PITCH_RAMP_DOWN,
    PITCH_RAMP_DOWN_PAUSE,
    PITCH_RAMP_DONE,
} PitchRampState_e;
static PitchRampState_e pitch_ramp_state;       // 斜坡测试状态机
static float pitch_ramp_torque;                 // 当前斜坡力矩，N·m，归一化上正
static float pitch_ramp_start_angle;            // 当前斜坡起始角度，rad
static float pitch_ramp_up_sum;                 // 向上脱离力矩累计和
static float pitch_ramp_down_sum;               // 向下脱离力矩累计和
static uint8_t pitch_ramp_completed_groups;     // 已完成组数
static uint32_t pitch_ramp_pause_ms;            // 暂停开始时间，ms
static uint32_t pitch_ramp_start_ms;            // 上电进入斜坡测试的时间，ms
static uint8_t pitch_ramp_up_valid_cnt;         // 向上的有效样本数（未打满上限的组）
static uint8_t pitch_ramp_down_valid_cnt;       // 向下的有效样本数
static uint8_t pitch_ramp_move_ticks;           // 角度变化连续满足阈值的控制周期数

void PitchIdentReset(void)
{
    pitch_ramp_state = PITCH_RAMP_IDLE;
    pitch_inertia_state = PITCH_INERTIA_IDLE;
    pitch_ramp_torque = 0;
}

float PitchInertia(float angle, float velocity)
{
    const uint32_t now_ms = (uint32_t)DWT_GetTimeline_ms();
    float torque_norm = 0.0f; // 归一化输出力矩，上为正，N·m
    if (pitch_inertia_state == PITCH_INERTIA_IDLE)
    {
        pitch_inertia_done = 0;
        pitch_inertia_alpha = 0.0f;
        pitch_inertia_j = 0.0f;
        pitch_inertia_j_avg = 0.0f;
        pitch_inertia_group = 1;
        pitch_inertia_t0_valid = 0;
        pitch_inertia_done_cnt = 0;
        pitch_inertia_j_sum = 0.0f;
        pitch_inertia_j_cnt = 0;
        pitch_inertia_measured = 0;
        pitch_inertia_start_ms = now_ms;
        pitch_inertia_state = PITCH_INERTIA_WAIT;
    }
    switch (pitch_inertia_state)
    {
    case PITCH_INERTIA_WAIT:
        torque_norm = 0.0f;
        if (now_ms - pitch_inertia_start_ms >= PITCH_INERTIA_START_DELAY_MS)
        {
            pitch_inertia_start_angle = angle;
            pitch_inertia_push_ms = now_ms;
            pitch_inertia_t0_valid = 0;
            pitch_inertia_measured = 0;
            pitch_inertia_state = PITCH_INERTIA_PUSH;
        }
        break;
    case PITCH_INERTIA_PUSH:
        torque_norm = pitch_inertia_torque;
        if (!pitch_inertia_t0_valid && velocity >= pitch_inertia_v0)
        {
            pitch_inertia_t0_valid = 1;
            pitch_inertia_t0_ms = now_ms;
        }
        if (!pitch_inertia_measured && pitch_inertia_t0_valid && velocity >= pitch_inertia_v1)
        {
            pitch_inertia_t1_ms = now_ms;
            const uint32_t dt_ms = pitch_inertia_t1_ms - pitch_inertia_t0_ms;
            if (dt_ms > 0)
            {
                pitch_inertia_alpha =
                    (pitch_inertia_v1 - pitch_inertia_v0) / ((float)dt_ms * 0.001f);
                const float net = pitch_inertia_torque -
                                  pitch_inertia_gravity -
                                  pitch_inertia_friction; // 净加速力矩，N·m
                pitch_inertia_j = net / pitch_inertia_alpha;
                pitch_inertia_j_sum += pitch_inertia_j;
                pitch_inertia_j_cnt++;
            }
            pitch_inertia_measured = 1;
            if (!pitch_inertia_hold)
            {
                pitch_inertia_done_cnt++;
                torque_norm = 0.0f;
                pitch_inertia_settle_ms = now_ms;
                pitch_inertia_state = PITCH_INERTIA_SETTLE;
            }
        }
        if (pitch_inertia_state == PITCH_INERTIA_PUSH &&
            (now_ms - pitch_inertia_push_ms >= PITCH_INERTIA_TIMEOUT_MS ||
            fabsf(angle - pitch_inertia_start_angle) >= PITCH_INERTIA_MAX_TRAVEL ||
            fabsf(velocity) >= PITCH_INERTIA_MAX_SPEED))
        {
            pitch_inertia_done_cnt++; // 超时/超限，本组不计数
            torque_norm = 0.0f;
            pitch_inertia_settle_ms = now_ms;
            pitch_inertia_state = PITCH_INERTIA_SETTLE;
        }
        break;
    case PITCH_INERTIA_SETTLE:
        torque_norm = 0.0f;
        if ((now_ms - pitch_inertia_settle_ms >= PITCH_INERTIA_SETTLE_MS &&
             fabsf(velocity) < 0.05f) ||
            now_ms - pitch_inertia_settle_ms >= 2500u)
        {
            if (pitch_inertia_done_cnt >= PITCH_INERTIA_GROUPS)
            {
                pitch_inertia_j_avg = (pitch_inertia_j_cnt > 0)
                                          ? pitch_inertia_j_sum / (float)pitch_inertia_j_cnt
                                          : 0.0f;
                pitch_inertia_done = 1;
                pitch_inertia_state = PITCH_INERTIA_DONE;
            }
            else
            {
                pitch_inertia_group = pitch_inertia_done_cnt + 1;
                pitch_inertia_start_angle = angle;
                pitch_inertia_push_ms = now_ms;
                pitch_inertia_t0_valid = 0;
                pitch_inertia_measured = 0;
                pitch_inertia_state = PITCH_INERTIA_PUSH;
            }
        }
        break;
    case PITCH_INERTIA_DONE:
    default:
        torque_norm = 0.0f;
        break;
    }
    return torque_norm;
}

float PitchRamp(float angle)
{
    const float max_torque = fabsf(pitch_torque_max);
    const uint32_t now_ms = (uint32_t)DWT_GetTimeline_ms();
    float torque_norm = 0.0f; // 归一化输出力矩，上为正，N·m
    if (pitch_ramp_state == PITCH_RAMP_IDLE)
    {
        pitch_ramp_torque = 0.0f;
        pitch_ramp_up_sum = 0.0f;
        pitch_ramp_down_sum = 0.0f;
        pitch_ramp_completed_groups = 0;
        pitch_ramp_up_last = 0.0f;
        pitch_ramp_down_last = 0.0f;
        pitch_ramp_up_avg = 0.0f;
        pitch_ramp_down_avg = 0.0f;
        pitch_ramp_gravity = 0.0f;
        pitch_ramp_friction = 0.0f;
        pitch_ramp_done = 0;
        pitch_ramp_up_fail_last = 0;
        pitch_ramp_down_fail_last = 0;
        pitch_ramp_up_valid_cnt = 0;
        pitch_ramp_down_valid_cnt = 0;
        pitch_ramp_move_ticks = 0;
        pitch_ramp_group = 1;
        pitch_ramp_start_ms = now_ms;
        pitch_ramp_state = PITCH_RAMP_WAIT;
    }

    switch (pitch_ramp_state)
    {
    case PITCH_RAMP_WAIT:
        torque_norm = 0.0f;
        if (now_ms - pitch_ramp_start_ms >= PITCH_RAMP_START_DELAY_MS)
        {
            pitch_ramp_torque = 0.0f;
            pitch_ramp_start_angle = angle;
            pitch_ramp_state = PITCH_RAMP_UP;
        }
        break;
    case PITCH_RAMP_UP:
        pitch_ramp_torque += PITCH_RAMP_RATE * 0.002f;
        if (pitch_ramp_torque > max_torque)
            pitch_ramp_torque = max_torque;
        torque_norm = pitch_ramp_torque;
        if (angle - pitch_ramp_start_angle > PITCH_RAMP_MOVE_THRESHOLD)
        {
            if (pitch_ramp_move_ticks < 255)
                pitch_ramp_move_ticks++;
        }
        else
        {
            pitch_ramp_move_ticks = 0;
        }
        if (pitch_ramp_move_ticks >= PITCH_RAMP_CONFIRM_TICKS)
        {
            pitch_ramp_up_last = pitch_ramp_torque;
            pitch_ramp_up_sum += pitch_ramp_torque;
            pitch_ramp_up_valid_cnt++;
            pitch_ramp_up_fail_last = 0;
            pitch_ramp_torque = 0.0f;
            torque_norm = 0.0f;
            pitch_ramp_move_ticks = 0;
            pitch_ramp_state = PITCH_RAMP_UP_PAUSE;
            pitch_ramp_pause_ms = now_ms;
        }
        else if (pitch_ramp_torque >= max_torque)
        {
            // 达到力矩上限仍未确认转动：记失败标志，不计入平均
            pitch_ramp_up_fail_last = 1;
            pitch_ramp_torque = 0.0f;
            torque_norm = 0.0f;
            pitch_ramp_move_ticks = 0;
            pitch_ramp_state = PITCH_RAMP_UP_PAUSE;
            pitch_ramp_pause_ms = now_ms;
        }
        break;
    case PITCH_RAMP_UP_PAUSE:
        torque_norm = 0.0f;
        if (now_ms - pitch_ramp_pause_ms >= PITCH_RAMP_SETTLE_MS)
        {
            pitch_ramp_torque = 0.0f;
            pitch_ramp_move_ticks = 0;
            pitch_ramp_start_angle = angle;
            pitch_ramp_state = PITCH_RAMP_DOWN;
        }
        break;
    case PITCH_RAMP_DOWN:
        pitch_ramp_torque -= PITCH_RAMP_RATE * 0.002f;
        if (pitch_ramp_torque < -max_torque)
            pitch_ramp_torque = -max_torque;
        torque_norm = pitch_ramp_torque;
        if (pitch_ramp_start_angle - angle > PITCH_RAMP_MOVE_THRESHOLD)
        {
            if (pitch_ramp_move_ticks < 255)
                pitch_ramp_move_ticks++;
        }
        else
        {
            pitch_ramp_move_ticks = 0;
        }
        if (pitch_ramp_move_ticks >= PITCH_RAMP_CONFIRM_TICKS)
        {
            pitch_ramp_down_last = pitch_ramp_torque;
            pitch_ramp_down_sum += pitch_ramp_torque;
            pitch_ramp_down_valid_cnt++;
            pitch_ramp_down_fail_last = 0;
            pitch_ramp_move_ticks = 0;
            pitch_ramp_completed_groups++;
            pitch_ramp_torque = 0.0f;
            torque_norm = 0.0f;
            if (pitch_ramp_completed_groups >= PITCH_RAMP_GROUPS)
            {
                pitch_ramp_up_avg = (pitch_ramp_up_valid_cnt > 0)
                                        ? pitch_ramp_up_sum / (float)pitch_ramp_up_valid_cnt
                                        : 0.0f;
                pitch_ramp_down_avg = (pitch_ramp_down_valid_cnt > 0)
                                          ? pitch_ramp_down_sum / (float)pitch_ramp_down_valid_cnt
                                          : 0.0f;
                pitch_ramp_gravity = 0.5f * (pitch_ramp_up_avg + pitch_ramp_down_avg);
                pitch_ramp_friction = 0.5f * (pitch_ramp_up_avg - pitch_ramp_down_avg);
                pitch_ramp_done = 1;
                pitch_ramp_state = PITCH_RAMP_DONE;
            }
            else
            {
                pitch_ramp_group = pitch_ramp_completed_groups + 1;
                pitch_ramp_state = PITCH_RAMP_DOWN_PAUSE;
                pitch_ramp_pause_ms = now_ms;
            }
        }
        else if (pitch_ramp_torque <= -max_torque)
        {
            pitch_ramp_down_fail_last = 1;
            pitch_ramp_move_ticks = 0;
            pitch_ramp_completed_groups++;
            pitch_ramp_torque = 0.0f;
            torque_norm = 0.0f;
            if (pitch_ramp_completed_groups >= PITCH_RAMP_GROUPS)
            {
                pitch_ramp_up_avg = (pitch_ramp_up_valid_cnt > 0)
                                        ? pitch_ramp_up_sum / (float)pitch_ramp_up_valid_cnt
                                        : 0.0f;
                pitch_ramp_down_avg = (pitch_ramp_down_valid_cnt > 0)
                                          ? pitch_ramp_down_sum / (float)pitch_ramp_down_valid_cnt
                                          : 0.0f;
                pitch_ramp_gravity = 0.5f * (pitch_ramp_up_avg + pitch_ramp_down_avg);
                pitch_ramp_friction = 0.5f * (pitch_ramp_up_avg - pitch_ramp_down_avg);
                pitch_ramp_done = 1;
                pitch_ramp_state = PITCH_RAMP_DONE;
            }
            else
            {
                pitch_ramp_group = pitch_ramp_completed_groups + 1;
                pitch_ramp_state = PITCH_RAMP_DOWN_PAUSE;
                pitch_ramp_pause_ms = now_ms;
            }
        }
        break;
    case PITCH_RAMP_DOWN_PAUSE:
        torque_norm = 0.0f;
        if (now_ms - pitch_ramp_pause_ms >= PITCH_RAMP_SETTLE_MS)
        {
            pitch_ramp_torque = 0.0f;
            pitch_ramp_move_ticks = 0;
            pitch_ramp_start_angle = angle;
            pitch_ramp_state = PITCH_RAMP_UP;
        }
        break;
    case PITCH_RAMP_DONE:
    default:
        torque_norm = 0.0f;
        break;
    }

    return torque_norm;
}
