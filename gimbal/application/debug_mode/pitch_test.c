#include "gimbal_pitch.h"
#include "pitch_ident.h"
#include "bsp_dwt.h"
#include <math.h>
#include "pitch_test.h"
volatile uint8_t pitch_pid_enable = 1;         // 默认开：遥控器(SW0/失联)是唯一许可开关，此位仅在实验开关冲突时自清

/* 临时阶跃测试：在 +0.15 rad 和 -0.15 rad 之间循环，PID 参数不改。 */
volatile uint8_t pitch_step_test = 0;          // 1=自动循环 ±0.15 rad，0=不使用阶跃
#define PITCH_STEP_AMPLITUDE 0.15f             // 阶跃幅值，rad（0.3→0.15：−0.3 超机械行程）
#define PITCH_STEP_HOLD_MS 3000u               // 每个目标保持时间，ms

/* 正弦跟随测试：目标角度 = amp·sin(2π·f·t)，看外环追随效果。 */
volatile uint8_t pitch_sine_test = 0;          // 1=正弦跟随测试，0=不使用
volatile float pitch_sine_amp = 0.15f;         // 正弦幅值，rad
volatile float pitch_sine_hz = 0.5f;           // 正弦频率，Hz

/* 速度内环直通测试：只追低速挡，追上并稳定 1 s 自动刹车，或撞到预警线被刹车。
 * 内环调好后再把 pitch_speed_test 置 0，回到角度-速度串级。 */
volatile uint8_t pitch_speed_test = 0;         // 1=速度内环直通测试，0=正常串级串级
volatile float pitch_speed_test_gear = 0.6f;   // 测试速度目标，rad/s（Ki=0 验证：0.2 → 0.4 → 0.6）
volatile uint8_t pitch_speed_test_result;      // 0=进行中 1=追上并稳定 2=撞预警线
#define PITCH_SPEED_TEST_TOL 0.05f             // 判定“追上”的速度误差阈值，rad/s
#define PITCH_SPEED_TEST_STABLE_MS 1000u       // 连续稳定时间，ms
#define PITCH_SPEED_TEST_START_DELAY_MS 8000u  // 开始前空窗期，ms（留时间点采样）

typedef enum
{
    PITCH_SPEED_TEST_IDLE = 0,
    PITCH_SPEED_TEST_WAIT,
    PITCH_SPEED_TEST_RUN,
    PITCH_SPEED_TEST_BRAKE,
    PITCH_SPEED_TEST_DONE,
} PitchSpeedTestState_e;
volatile uint8_t pitch_speed_test_state;       // 0=空闲 1=等待 2=追速度 3=刹车 4=结束
static uint8_t pitch_step_started;      // 角度阶跃计时是否已启动
static uint32_t pitch_step_last_ms;     // 上次切换角度目标的时间，ms
static int8_t pitch_step_sign = 1;      // 当前角度阶跃方向：+1=+0.3 rad，-1=-0.3 rad
static uint8_t pitch_sine_started;      // 正弦测试计时是否已启动
static uint32_t pitch_sine_t0_ms;       // 正弦测试起始时刻，ms
static uint32_t pitch_speed_test_ok_ms; // 速度误差连续合格的开始时间，ms
static uint32_t pitch_speed_test_start_ms; // 进入速度测试的时间，ms
volatile uint8_t pitch_test_conflict;

// 切换实验必须经过一拍撤力，清空控制器状态。失联后需要重新置 EP 许可。
AxisTestInput PitchTestUpdate(uint8_t permitted, float angle, float velocity)
{
    static GimbalTestMode_e last;
    pitch_test_conflict = !!pitch_step_test + !!pitch_speed_test + !!pitch_sine_test +
                          !!pitch_ramp_test + !!pitch_inertia_test > 1;
    if (pitch_test_conflict) pitch_pid_enable = 0;
    GimbalTestMode_e mode = !pitch_pid_enable ? TEST_IDLE :
        pitch_step_test ? TEST_STEP : pitch_sine_test ? TEST_SINE :
        pitch_speed_test ? TEST_SPEED : pitch_ramp_test ? TEST_RAMP :
        pitch_inertia_test ? TEST_INERTIA : TEST_REMOTE;
    if (last != mode)
    {
        last = mode;
        pitch_step_started = pitch_sine_started = 0;
        pitch_speed_test_state = PITCH_SPEED_TEST_IDLE;
        pitch_speed_test_ok_ms = 0;
        PitchIdentReset();
        return (AxisTestInput){0};
    }
    if (mode == TEST_INERTIA)
        return (AxisTestInput){mode, PitchInertia(angle, velocity), 0};
    if (mode == TEST_RAMP)
        return (AxisTestInput){mode, PitchRamp(angle), 0};
    if (mode == TEST_SPEED)
    {
        float speed_ref = 0;
        const uint32_t now_ms = (uint32_t)DWT_GetTimeline_ms();
        if (pitch_speed_test_state == PITCH_SPEED_TEST_IDLE)
        {
            pitch_speed_test_state = PITCH_SPEED_TEST_WAIT;
            pitch_speed_test_result = 0;
            pitch_speed_test_start_ms = now_ms;
            pitch_speed_test_ok_ms = now_ms;
        }
        switch (pitch_speed_test_state)
        {
        case PITCH_SPEED_TEST_WAIT:
            speed_ref = 0.0f;
            if (now_ms - pitch_speed_test_start_ms >= PITCH_SPEED_TEST_START_DELAY_MS)
            {
                pitch_speed_test_ok_ms = now_ms;
                pitch_speed_test_state = PITCH_SPEED_TEST_RUN;
            }
            break;
        case PITCH_SPEED_TEST_RUN:
            speed_ref = pitch_speed_test_gear;
            if (fabsf(speed_ref - pitch_debug_velocity_f) < PITCH_SPEED_TEST_TOL)
            {
                if (now_ms - pitch_speed_test_ok_ms >= PITCH_SPEED_TEST_STABLE_MS)
                {
                    pitch_speed_test_result = 1; // 追上并稳定
                    pitch_speed_test_state = PITCH_SPEED_TEST_BRAKE;
                }
            }
            else
            {
                pitch_speed_test_ok_ms = now_ms;
            }
            if ((speed_ref > 0 && angle >= pitch_warn_angle_max) || (speed_ref < 0 && angle <= pitch_warn_angle_min))
            {
                pitch_speed_test_result = 2; // 撞上限预警线
                pitch_speed_test_state = PITCH_SPEED_TEST_BRAKE;
            }
            break;
        case PITCH_SPEED_TEST_BRAKE:
            speed_ref = 0.0f;
            if (fabsf(velocity) < 0.03f)
                pitch_speed_test_state = PITCH_SPEED_TEST_DONE;
            break;
        case PITCH_SPEED_TEST_DONE:
        default:
            speed_ref = 0.0f;
            break;
        }
        return (AxisTestInput){mode, speed_ref, pitch_speed_test_state == PITCH_SPEED_TEST_BRAKE};
    }
    float target = angle;
    if (pitch_sine_test)
    {
        const uint32_t now_ms = (uint32_t)DWT_GetTimeline_ms();
        if (!pitch_sine_started)
        {
            pitch_sine_started = 1;
            pitch_sine_t0_ms = now_ms;
        }
        const float ts = (float)(now_ms - pitch_sine_t0_ms) * 0.001f; // 正弦已运行时间，s
        target = pitch_sine_amp * sinf(6.283185307f * pitch_sine_hz * ts); // 正弦目标角度，rad
    }
    else if (pitch_step_test)
    {
        const uint32_t now_ms = (uint32_t)DWT_GetTimeline_ms();
        if (!pitch_step_started)
        {
            pitch_step_started = 1;
            pitch_step_sign = 1;
            pitch_step_last_ms = now_ms;
        }
        if (now_ms - pitch_step_last_ms >= PITCH_STEP_HOLD_MS)
        {
            pitch_step_last_ms = now_ms;
            pitch_step_sign = -pitch_step_sign;
        }
        target = (pitch_step_sign > 0) ? PITCH_STEP_AMPLITUDE : -PITCH_STEP_AMPLITUDE;
    }
    return (AxisTestInput){mode, target, 0};
}
