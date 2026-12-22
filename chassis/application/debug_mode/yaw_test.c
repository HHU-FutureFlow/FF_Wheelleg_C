#include "yaw_test.h"
#include "gimbal_wave.h"
#include "bsp_dwt.h"

volatile uint8_t yaw_wave_enable = 0;
volatile uint8_t yaw_wave_type = 0;
volatile uint8_t yaw_wave_loop = 0;
volatile float yaw_wave_angle_amp = 0.15f;
volatile float yaw_wave_speed_amp = 0.8f;
volatile float yaw_wave_period = 3.0f;
volatile float yaw_wave_duty = 0.5f;
volatile float yaw_wave_phase = 0.f;
volatile float yaw_wave_offset = 0.f;
volatile uint8_t yaw_wave_running = 0;
volatile float yaw_wave_value = 0.f;
volatile uint8_t yaw_test_conflict = 0;
volatile float yaw_actual_torque = 0.f;
volatile float yaw_actual_speed = 0.f;
volatile float yaw_pid_torque = 0.f;
volatile float yaw_angle_i_max = 20.94f;
volatile float yaw_speed_i_max = 7.f;
volatile float yaw_angle_d_tau = 0.f;
volatile float yaw_speed_d_tau = 0.f;
volatile uint8_t yaw_ramp_test = 0;
volatile uint8_t yaw_inertia_test = 0;
volatile float yaw_angle_err = 0.f;
volatile float yaw_speed_err = 0.f;

/* 新控制器（LQR + ESO + bias）调试镜像：只台架固件有 */
volatile float yaw_dbg_e_theta;   // 角度误差（实测−参考），rad
volatile float yaw_dbg_e_omega;   // 角速度误差（实测−参考），rad/s
volatile float yaw_dbg_ff_alpha;  // 惯量前馈 J·α_ref，N·m
volatile float yaw_dbg_ff_visc;   // 粘性阻尼前馈 B·ω_ref，N·m
volatile float yaw_dbg_ff_coul;   // 库仑摩擦前馈，N·m
volatile float yaw_dbg_tau_ff;    // 前馈合计，N·m
volatile float yaw_dbg_tau_p;     // P 项，N·m
volatile float yaw_dbg_tau_d;     // D 项，N·m
volatile float yaw_dbg_tau_i;     // I 项，N·m
volatile float yaw_dbg_tau_lqr;   // LQR 输出，N·m
volatile float yaw_dbg_z1;        // ESO 估计角度，rad
volatile float yaw_dbg_z2;        // ESO 估计角速度，rad/s
volatile float yaw_dbg_z3;        // ESO 估计扰动，rad/s^2
volatile float yaw_dbg_tau_eso;   // ESO 补偿力矩，N·m
volatile float yaw_dbg_tau_bias;  // bias 力矩，N·m
volatile float yaw_dbg_tau_cmd;   // 最终输出力矩，N·m

AxisTestInput YawTestUpdate(uint8_t permitted, float angle, float speed)
{
    static GimbalTestMode_e last;
    static WaveState state;
    static uint8_t last_type;
    const uint32_t now = (uint32_t)DWT_GetTimeline_ms();
    const uint8_t wave = yaw_wave_enable, ramp = yaw_ramp_test, inertia = yaw_inertia_test;
    WaveConfig c = {yaw_wave_type, yaw_wave_loop, 0, yaw_wave_period,
                    yaw_wave_offset, yaw_wave_duty, yaw_wave_phase};
    c.amp = c.loop == WAVE_SPEED ? yaw_wave_speed_amp : yaw_wave_angle_amp;
    yaw_test_conflict = wave + ramp + inertia > 1;
    GimbalTestMode_e mode = !permitted || yaw_test_conflict ? TEST_IDLE :
        ramp ? TEST_RAMP : inertia ? TEST_INERTIA : !wave ? TEST_REMOTE :
        c.loop == WAVE_SPEED ? TEST_SPEED : TEST_ANGLE;
    if (mode != last || (wave && last_type != c.type))
    {
        last = mode;
        last_type = c.type;
        state = (WaveState){angle, 0, now};
        YawIdentReset();
        yaw_wave_running = 0;
        yaw_wave_value = 0;
        return (AxisTestInput){0};
    }
    if (mode == TEST_IDLE || mode == TEST_REMOTE)
        return (AxisTestInput){mode, 0, 0};
    if (mode == TEST_RAMP || mode == TEST_INERTIA)
    {
        float torque = YawIdentify(mode == TEST_RAMP, now - state.last_ms, angle - state.center, speed);
        return (AxisTestInput){mode, torque, 0};
    }
    float value;
    if (!WaveNext(&state, c, now, &value))
    {
        last = TEST_IDLE;
        yaw_wave_running = 0;
        yaw_wave_value = 0;
        return (AxisTestInput){0};
    }
    yaw_wave_value = value;
    yaw_wave_running = 1;
    return (AxisTestInput){mode, value, 0};
}
