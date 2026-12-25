#include "yaw_test.h"
#include "gimbal_wave.h"
#include "bsp_dwt.h"
#include "vision_target_rx.h"
#include "mouse_yaw_rx.h"

#define YAW_R2D 57.29577951f

volatile uint8_t yaw_wave_enable = 0;
volatile uint8_t yaw_wave_type = 0;
volatile uint8_t yaw_wave_loop = 1;
volatile float yaw_wave_angle_amp = 0.10f; // 2026-12-22 角度正弦由 4 Hz、±0.05 rad 调至 8 Hz、±0.10 rad
volatile float yaw_wave_speed_amp = 0.5f;
volatile float yaw_wave_period = 0.125f;
volatile float yaw_wave_duty = 0.5f;
volatile float yaw_wave_phase = 0.f;
volatile float yaw_wave_offset = 0.f;
volatile uint8_t yaw_wave_running = 0;
volatile float yaw_wave_value = 0.f;
volatile float yaw_actual_torque = 0.f;
volatile float yaw_actual_speed = 0.f;
volatile float yaw_pid_torque = 0.f;
volatile float yaw_angle_i_max = 20.94f;
volatile float yaw_speed_i_max = 1.f;
volatile float yaw_angle_d_tau = 0.f;
volatile float yaw_speed_d_tau = 0.f;
volatile uint8_t yaw_ramp_test = 0;
volatile uint8_t yaw_inertia_test = 0;
volatile float yaw_angle_err = 0.f;
volatile float yaw_angle_err_deg = 0.f;
volatile float yaw_speed_err = 0.f;
// 度数镜像，仅供 EP 显示，速度环链路不消费。
volatile float yaw_wave_value_deg = 0.f;    // 激励目标，°/s（角度环时 °）
volatile float yaw_speed_ref_deg = 0.f;     // 速度环最终目标，°/s
volatile float yaw_actual_speed_deg = 0.f;  // 实际速度，°/s

volatile float yaw_feedback_angle_deg, yaw_feedback_speed_deg; // 所选反馈，°、°/s
AxisTestInput YawTestUpdate(uint8_t permitted, float angle, float speed, float feedback,
                            VisionYawCommand *vision)
{
    *vision = (VisionYawCommand){0};
    static float hold_angle;
    static uint8_t holding;
    static GimbalTestMode_e last;
    static WaveState state;
    static uint8_t last_type, last_wave;
    const uint32_t now = (uint32_t)DWT_GetTimeline_ms();
    const uint8_t wave = yaw_wave_enable, ramp = yaw_ramp_test, inertia = yaw_inertia_test;
    WaveConfig c = {yaw_wave_type, yaw_wave_loop, 0, yaw_wave_period,
                    yaw_wave_offset, yaw_wave_duty, yaw_wave_phase};
    c.amp = c.loop == WAVE_SPEED ? yaw_wave_speed_amp : yaw_wave_angle_amp;
    uint8_t mouse_active = 0;
    const float mouse_step = MouseYawRxStep(0.002f, permitted && !wave && !ramp && !inertia, &mouse_active);
    // 辨识和波形独立选择，手动控制不能抢占测试或积压鼠标增量。
    GimbalTestMode_e mode = !permitted ? TEST_IDLE :
        ramp ? TEST_RAMP : inertia ? TEST_INERTIA : mouse_active ? TEST_REMOTE :
        !wave ? TEST_ANGLE : c.loop == WAVE_SPEED ? TEST_SPEED : TEST_ANGLE;
    if (mode != last || wave != last_wave || (wave && last_type != c.type))
    {
        holding = 0;
        last = mode;
        last_type = c.type;
        last_wave = wave;
        state = (WaveState){mode == TEST_ANGLE ? feedback : angle, 0, now};
        YawIdentReset();
        yaw_wave_running = 0;
        yaw_wave_value = 0;
        yaw_wave_value_deg = 0;
        if (mode == TEST_IDLE)
            return (AxisTestInput){0};
    }
    if (!permitted) return (AxisTestInput){0};
    if (mode == TEST_RAMP || mode == TEST_INERTIA)
    {
        float torque = YawIdentify(mode == TEST_RAMP, now - state.last_ms, angle - state.center, speed);
        return (AxisTestInput){mode, torque, 0};
    }
    if (mode == TEST_REMOTE)
        return (AxisTestInput){TEST_REMOTE, mouse_step, 0}; // value = 本 2 ms 拍目标角增量 rad，vision 保持全 0
    if (!wave)
    {
        // 无新鲜视觉目标时保持当前反馈角，不撤力。
        const uint8_t fresh = VisionYawTarget(feedback, vision);
        if (!fresh && !holding) hold_angle = feedback;
        holding = !fresh;
        if (holding) vision->angle = hold_angle;
        yaw_wave_running = 0;
        return (AxisTestInput){.mode = TEST_ANGLE, .value = vision->angle};
    }
    float value;
    if (!WaveNext(&state, c, now, &value))
    {
        last = TEST_IDLE;
        yaw_wave_running = 0;
        yaw_wave_value = 0;
        yaw_wave_value_deg = 0;
        return (AxisTestInput){0};
    }
    yaw_wave_value = value;
    yaw_wave_value_deg = value * YAW_R2D;
    yaw_wave_running = 1;
    return (AxisTestInput){mode, value, 0};
}
