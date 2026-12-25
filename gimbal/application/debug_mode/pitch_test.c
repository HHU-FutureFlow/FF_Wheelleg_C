#include "pitch_test.h"
#include <math.h>
#include <string.h>
#include "gimbal_wave.h"
#include "bsp_dwt.h"
#include "vision_target_tx.h"
#include "mouse_bench.h"

// 2026-12-22 保留断电前角度正弦配置，上电仍由 EP 单独开启目标波形。
volatile float pitch_wave_stop_s = 0.f;
volatile uint8_t pitch_wave_settled;
float pitch_motion_rate, pitch_motion_acc;
uint8_t pitch_motion_valid;
volatile uint8_t pitch_wave_enable = 0;
volatile uint8_t pitch_wave_type = 0;
volatile uint8_t pitch_wave_loop = 1;
volatile float pitch_wave_angle_amp = 0.15f;
volatile float pitch_wave_speed_amp = 0.3f;
volatile float pitch_wave_period = 1.0f;
volatile float pitch_wave_duty = 0.5f;
volatile float pitch_wave_phase = 0.f;
volatile float pitch_wave_offset = 0.f;
volatile uint8_t pitch_wave_running = 0;
volatile float pitch_wave_value = 0.f;
volatile float pitch_actual_angle = 0.f;
volatile float pitch_actual_torque = 0.f;
volatile float pitch_actual_speed = 0.f;
volatile float pitch_pid_torque = 0.f;
volatile float pitch_angle_i_max = 20.94f;
volatile float pitch_speed_i_max = 2.0f;
volatile float pitch_angle_d_tau = 0.f;
volatile float pitch_speed_d_tau = 0.001f;

// 0.01° 向上取整，末桶为 >10°，溢出时 P95 记为 -1，不能当作达标。
enum { PITCH_HIST_OVER = 1001 };
static uint32_t histogram[PITCH_HIST_OVER + 1];
static float sum_sq;
static uint8_t collect;
volatile PitchWaveStats pitch_stats;

static void PitchStatsStart(void)
{
    memset(histogram, 0, sizeof histogram);
    sum_sq = 0.f;
    pitch_stats = (PitchWaveStats){.p95 = -1.f};
}

static void PitchStatsFinish(void)
{
    const uint32_t n = pitch_stats.count;
    if (!n || pitch_stats.done) return;
    uint32_t rank = n - n / 20u; // ceil(0.95*n)
    for (unsigned i = 0; i < PITCH_HIST_OVER; ++i)
    {
        if (histogram[i] >= rank)
        {
            pitch_stats.p95 = i * 0.01f;
            break;
        }
        rank -= histogram[i];
    }
    pitch_stats.rms = sqrtf(sum_sq / n);
    pitch_stats.done = 1;
}

void PitchStatsUpdate(float error_deg, float angle_deg, uint8_t warn, uint8_t brake)
{
    if (!collect || pitch_stats.done || !isfinite(error_deg) || !isfinite(angle_deg)) return;
    const float e = fabsf(error_deg);
    ++histogram[e > 10.f ? PITCH_HIST_OVER : (unsigned)ceilf(e * 100.f)];
    sum_sq += e * e;
    if (!pitch_stats.count || angle_deg < pitch_stats.min_angle) pitch_stats.min_angle = angle_deg;
    if (!pitch_stats.count || angle_deg > pitch_stats.max_angle) pitch_stats.max_angle = angle_deg;
    pitch_stats.peak = fmaxf(pitch_stats.peak, e);
    ++pitch_stats.count;
    pitch_stats.warns += warn != 0;
    pitch_stats.brakes += brake != 0;
    pitch_stats.clipped += !pitch_motion_valid;
    if (pitch_motion_rate > 0.f)
        pitch_stats.up_mean += (error_deg - pitch_stats.up_mean) / ++pitch_stats.up_count;
    else if (pitch_motion_rate < 0.f)
        pitch_stats.down_mean += (error_deg - pitch_stats.down_mean) / ++pitch_stats.down_count;
}

// 与 WaveNext 使用同一相位。收波时同步求包络的一、二阶导数，避免停波后仍有前馈。
static float PitchSineMotion(const WaveState *s, WaveConfig c, float elapsed, float stop)
{
    const float pi = 3.141592654f, w = 2.f * pi / c.period;
    const float phase = 2.f * pi * s->cycles + c.phase;
    const float x = c.amp * sinf(phase), v = c.amp * w * cosf(phase);
    float k = 1.f, dk = 0.f, ddk = 0.f;
    if (stop > 0.f && isfinite(stop))
    {
        const float end = fmaxf(stop, c.period);
        if (elapsed >= end || pitch_wave_settled)
        {
            pitch_wave_settled = 1;
            return s->center + c.offset;
        }
        if (elapsed > end - c.period)
        {
            const float b = pi / c.period;
            const float p = b * (elapsed - end + c.period);
            k = 0.5f * (1.f + cosf(p));
            dk = -0.5f * b * sinf(p);
            ddk = -0.5f * b * b * cosf(p);
        }
    }
    pitch_motion_rate = k * v + dk * x;
    pitch_motion_acc = (ddk - k * w * w) * x + 2.f * dk * v;
    return s->center + c.offset + k * x;
}

static uint8_t vision_valid;

uint8_t PitchVisionActive(void)
{
    return vision_valid;
}

AxisTestInput PitchTestUpdate(uint8_t permitted, float angle, float speed, float feedback_angle)
{
    static uint32_t start_ms;

    pitch_motion_rate = pitch_motion_acc = 0.f;
    collect = 0;
    pitch_motion_valid = 0;
    static float hold_angle;
    static uint8_t holding;
    static GimbalTestMode_e last;
    static WaveState state;
    static uint8_t last_type, last_wave;
    const uint32_t now = (uint32_t)DWT_GetTimeline_ms();
    const uint8_t wave = pitch_wave_enable, ramp = pitch_ramp_test, inertia = pitch_inertia_test;
    WaveConfig c = {pitch_wave_type, pitch_wave_loop, 0, pitch_wave_period,
                    pitch_wave_offset, pitch_wave_duty, pitch_wave_phase};
    c.amp = c.loop == WAVE_SPEED ? pitch_wave_speed_amp : pitch_wave_angle_amp;
    uint8_t mouse_active = 0;
    const float mouse_step = MouseBenchPitchStep(0.002f, permitted && !wave && !ramp && !inertia, &mouse_active);
    // 辨识和波形独立选择，手动控制不能抢占测试或积压鼠标增量。
    GimbalTestMode_e mode = !permitted ? TEST_IDLE :
        ramp ? TEST_RAMP : inertia ? TEST_INERTIA : mouse_active ? TEST_REMOTE :
        !wave ? TEST_ANGLE : c.loop == WAVE_SPEED ? TEST_SPEED : TEST_ANGLE;
    const uint8_t changed = mode != last || wave != last_wave || (wave && last_type != c.type);
    if (changed)
    {
        vision_valid = 0;
        pitch_wave_settled = 0;
        start_ms = now;
        holding = 0;
        last = mode;
        last_type = c.type;
        last_wave = wave;
        state = (WaveState){feedback_angle, 0, now}; // 辨识仍传机械角，波形中心跟随外环坐标
        PitchIdentReset();
        pitch_wave_running = 0;
        pitch_wave_value = 0;
        if (mode == TEST_IDLE)
            return (AxisTestInput){0};
    }
    if (!permitted) return (AxisTestInput){0};
    if (mode == TEST_RAMP || mode == TEST_INERTIA)
    {
        float torque = mode == TEST_RAMP ? PitchRamp(angle) : PitchInertia(angle, speed);
        return (AxisTestInput){mode, torque, 0};
    }
    if (mode == TEST_REMOTE)
        return (AxisTestInput){TEST_REMOTE, mouse_step, 0}; // value = 本 2 ms 拍目标角增量 rad
    if (!wave)
    {
        // 无新鲜视觉目标时保持当前反馈角，不撤力。
        float target = feedback_angle;
        float rate, acc;
        const uint8_t fresh = VisionPitchMotion(&target, &rate, &acc);
        // 丢帧首拍锁住当前反馈角，避免每拍追随外力漂移。
        if (!fresh && !holding) hold_angle = feedback_angle;
        holding = !fresh;
        if (holding) target = hold_angle;
        if (fresh && vision_valid)
        {
            pitch_motion_rate = rate;
            pitch_motion_acc = acc;
            pitch_motion_valid = 1;
        }
        vision_valid = fresh;
        pitch_wave_running = 0;
        return (AxisTestInput){TEST_ANGLE, target, 0};
    }
    float value;
    if (!WaveNext(&state, c, now, &value))
    {
        last = TEST_IDLE;
        pitch_wave_running = 0;
        pitch_wave_value = 0;
        return (AxisTestInput){0};
    }
    if (mode == TEST_ANGLE && c.type == WAVE_SINE)
    {
        const float stop = pitch_wave_stop_s;
        const float elapsed = (now - start_ms) * 0.001f;
        if (changed) PitchStatsStart();
        // 首周期留给跟踪建立，最后一周期收波。其间只取整数个完整周期。
        if (isfinite(stop) && stop >= 3.f * c.period)
        {
            const float until = (floorf(stop / c.period) - 1.f) * c.period;
            collect = elapsed >= c.period && elapsed < until;
            if (elapsed >= until) PitchStatsFinish();
        }
        value = PitchSineMotion(&state, c, elapsed, stop);
        pitch_motion_valid = !changed;
        if (changed)
            pitch_motion_rate = pitch_motion_acc = 0.f;
    }
    pitch_wave_value = value;
    pitch_wave_running = 1;
    return (AxisTestInput){mode, value, 0};
}
