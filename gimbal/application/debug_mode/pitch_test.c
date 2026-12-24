#include "pitch_test.h"
#include "gimbal_wave.h"
#include "bsp_dwt.h"
#include "vision_target_tx.h"
#include "mouse_bench.h"

// 2026-12-22 保留断电前角度正弦配置，上电仍由 EP 单独开启目标波形。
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

AxisTestInput PitchTestUpdate(uint8_t permitted, float angle, float speed, float feedback_angle)
{
    static GimbalTestMode_e last;
    static WaveState state;
    static uint8_t last_type, last_wave;
    const uint32_t now = (uint32_t)DWT_GetTimeline_ms();
    const uint8_t wave = pitch_wave_enable, ramp = pitch_ramp_test, inertia = pitch_inertia_test;
    WaveConfig c = {pitch_wave_type, pitch_wave_loop, 0, pitch_wave_period,
                    pitch_wave_offset, pitch_wave_duty, pitch_wave_phase};
    c.amp = c.loop == WAVE_SPEED ? pitch_wave_speed_amp : pitch_wave_angle_amp;
    uint8_t mouse_active = 0;
    const float mouse_step = MouseBenchPitchStep(0.002f, permitted, &mouse_active);
    // 唯一使能门控为云台板 bench_enable（由 permitted 传入）；鼠标源优先于波形/视觉，波形/视觉选择保持原样。
    GimbalTestMode_e mode = !permitted ? TEST_IDLE :
        ramp ? TEST_RAMP : inertia ? TEST_INERTIA : mouse_active ? TEST_REMOTE :
        !wave ? TEST_ANGLE : c.loop == WAVE_SPEED ? TEST_SPEED : TEST_ANGLE;
    if (mode != last || wave != last_wave || (wave && last_type != c.type))
    {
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
        VisionPitchTarget(&target);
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
    pitch_wave_value = value;
    pitch_wave_running = 1;
    return (AxisTestInput){mode, value, 0};
}
