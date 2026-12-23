#include "pitch_test.h"
#include "gimbal_wave.h"
#include "bsp_dwt.h"
#include "vision_target_tx.h"

volatile uint8_t pitch_vision_enable;

// 2026-12-22 保留断电前角度正弦配置，上电仍由 EP 单独开启波形和出力。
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
volatile uint8_t pitch_test_conflict = 0;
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
    static uint8_t last_type;
    const uint32_t now = (uint32_t)DWT_GetTimeline_ms();
    const uint8_t wave = pitch_wave_enable, ramp = pitch_ramp_test, inertia = pitch_inertia_test;
    WaveConfig c = {pitch_wave_type, pitch_wave_loop, 0, pitch_wave_period,
                    pitch_wave_offset, pitch_wave_duty, pitch_wave_phase};
    c.amp = c.loop == WAVE_SPEED ? pitch_wave_speed_amp : pitch_wave_angle_amp;
    const uint8_t vision = pitch_vision_enable;
    pitch_test_conflict = wave + ramp + inertia + (vision != 0) > 1;
    if (vision)
    {
        float target;
        last = TEST_IDLE;
        pitch_wave_running = 0;
        if (vision != 1 || !permitted || pitch_test_conflict || !VisionPitchTarget(&target))
            return (AxisTestInput){TEST_IDLE, 0, 0};
        return (AxisTestInput){TEST_ANGLE, target, 0};
    }
    GimbalTestMode_e mode = !permitted || pitch_test_conflict ? TEST_IDLE :
        ramp ? TEST_RAMP : inertia ? TEST_INERTIA : !wave ? TEST_REMOTE :
        c.loop == WAVE_SPEED ? TEST_SPEED : TEST_ANGLE;
    if (mode != last || (wave && last_type != c.type))
    {
        last = mode;
        last_type = c.type;
        state = (WaveState){feedback_angle, 0, now}; // 辨识仍传机械角，波形中心跟随外环坐标
        PitchIdentReset();
        pitch_wave_running = 0;
        pitch_wave_value = 0;
        return (AxisTestInput){0};
    }
    if (mode == TEST_IDLE || mode == TEST_REMOTE)
        return (AxisTestInput){mode, 0, 0};
    if (mode == TEST_RAMP || mode == TEST_INERTIA)
    {
        float torque = mode == TEST_RAMP ? PitchRamp(angle) : PitchInertia(angle, speed);
        return (AxisTestInput){mode, torque, 0};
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
