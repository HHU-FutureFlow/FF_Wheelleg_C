// 正式和台架共用 2026-12-22 上仰为正的机械标定与 IMU 双环。
// 标定说明沿用原文件。init_flag 仅表示收到过首帧，不能判定反馈是否超时。
#include "robot_def.h"
#include "gimbal_pitch.h"
#include "dmmotor.h"
#include "robot_cmd.h"
#include "pitch_filter.h"
#include "dm4310_config.h"
#if GIMBAL_BENCH
#include "pitch_test.h"
#include "pitch_alignment.h"
#include "vision_target_tx.h"
#include "mouse_bench.h"
#endif
#include "pitch_imu.h"
#include "pitch_compensation.h"
#include <math.h>

#define GIMBAL_PITCH_CAN_ID 7 // pitch 电机 CAN ID
static DMMotorInstance *pitch_motor;

volatile float pitch_target_angle = 0.0f;      // pitch 目标角度，rad（水平为 0，上仰为正）
// 2026-12-21 台架实测：上仰时原始角减小，反馈和输出统一取反。
PITCH_PARAM float pitch_zero_angle = -2.682f;
PITCH_PARAM int8_t pitch_sign = -1;
// 2026-12-22 IMU 双环实测配置。3 s 角度方波的 ±0.5° 时间达标率为 79.56%。
// 2026-12-25 正弦台架：外环 Kp 17→40，两环 Ki 0.2/0.021→0。配合双前馈，
// 2 s、1 s、0.5 s 的 P95 为 0.54°、0.27°、0.40°。正式遥控手感待实测。
PITCH_PARAM float pitch_angle_kp = 40.0f;
PITCH_PARAM float pitch_angle_ki = 0.0f;
PITCH_PARAM float pitch_angle_kd = 0.0f;          // 角度环 Kd
PITCH_PARAM float pitch_speed_kp = 0.7f;          // 速度环 Kp（台架定稿统一，原正式 0.5；勿超 ~0.8 防 47 Hz 共振）
PITCH_PARAM float pitch_speed_ki = 0.0f;
PITCH_PARAM float pitch_speed_kd = 0.0021f;
PITCH_PARAM float pitch_angle_max_speed = 3.0f;  // 外环限速 rad/s（台架定稿统一，原正式 2.0）
/* 2026-12-25 用户确认：Pitch 限矩正式与台架统一为 7 N·m（原正式 2 N·m、台架 7 N·m）。
 * 台架鼠标调参在该限矩下定稿；正式版 PITCH_PARAM 仍为 const，修改需重编译烧录。
 * 机械端点截断与 PitchBrake 限位刹车逻辑不变，限矩只约束闭环+前馈总力矩。 */
PITCH_PARAM float pitch_torque_max = 7.0f;


/* 限位预警/刹车：停止距离 s_stop = v²/(2a) + |v|·T_delay，a=(T_brake−重力−摩擦)/J。
 * 预警线 x_warn = x_limit ∓ (v_max²/(2a) + v_max·T_delay + margin)。 */
// 电机原始端点 -3.3072 / -2.12081 rad。保护始终使用机械坐标。
PITCH_PARAM float pitch_limit_max = 0.62520f;
PITCH_PARAM float pitch_limit_min = -0.56119f;
PITCH_PARAM float pitch_limit_margin = 0.02f;  // 预警额外余量，rad
PITCH_PARAM float pitch_limit_delay_s = 0.02f; // 刹车生效延迟，s
PITCH_PARAM float pitch_brake_torque = 0.8f;   // 刹车时反向力矩，N·m
volatile float pitch_limit_a_brake;         // 估算刹车减速度，rad/s²
volatile float pitch_warn_angle_max;        // 上限预警线，rad
volatile float pitch_warn_angle_min;        // 下限预警线，rad
volatile float pitch_stop_dist;             // 当前速度需要的停止距离，rad
volatile uint8_t pitch_limit_warn;          // 1=进入预警区
volatile uint8_t pitch_limit_brake;         // 1=正在刹车

volatile float pitch_debug_angle_err;  // 角度误差，rad
volatile float pitch_debug_speed_err;  // 速度误差 = 速度目标 - 实测速度，rad/s
volatile float pitch_debug_speed_ref;  // 角度环输出/速度目标，rad/s
volatile float pitch_debug_torque;     // 速度环输出/下发力矩，N·m
volatile float pitch_actual_angle_deg; // 度数镜像，仅供 EP 显示/准度核对

#if GIMBAL_BENCH
volatile float pitch_target_angle_deg, pitch_actual_speed_deg, pitch_speed_ref_deg;
volatile float pitch_feedback_angle_deg, pitch_feedback_speed_deg;
volatile float pitch_angle_err_deg, pitch_imu_diff_deg, pitch_encoder_raw_rad;
volatile uint8_t pitch_encoder_online;

static void PitchObserve(void)
{
    pitch_target_angle_deg = pitch_target_angle * PITCH_DEG_PER_RAD;
    pitch_speed_ref_deg = pitch_debug_speed_ref * PITCH_DEG_PER_RAD;
    pitch_angle_err_deg = pitch_debug_angle_err * PITCH_DEG_PER_RAD;
    PitchAlignmentUpdate(BenchOutputAllowed(), pitch_encoder_online, pitch_target_angle_deg,
                         pitch_actual_angle_deg, pitch_actual_speed);
}
#endif

static uint8_t active;
#if GIMBAL_BENCH
static uint8_t last_mouse_remote; // 鼠标台架切入首拍锚定当前反馈角，避免从上一源残留目标跳变
volatile uint8_t pitch_home_auto_enable = 1;
volatile float pitch_home_speed = 1.0f;
volatile float pitch_home_tol = 0.02f;
volatile float pitch_home_still_rad_s = 0.05f;
volatile uint32_t pitch_home_settle_ms = 200u;
volatile uint32_t pitch_home_timeout_ms = 4000u;
volatile uint8_t pitch_home_state = 0;
static uint32_t ph_state_ms, ph_last_ms, ph_still_ms;
static float ph_target;
#endif
#if !GIMBAL_BENCH
static uint8_t home_pending;
#endif
static PIDInstance pitch_angle_pid; // pitch 角度外环
static PIDInstance pitch_speed_pid; // pitch 速度内环

void GimbalPitchInit(void)
{
    active = 0;
#if !GIMBAL_BENCH
    home_pending = 1;
#endif
    Motor_Init_Config_s config = {
        .can_init_config = {
            .can_handle = &hcan2,       // Pitch 使用 CAN2
            .tx_id = GIMBAL_PITCH_CAN_ID, // pitch 电机控制/反馈 CAN ID
            .rx_id = GIMBAL_PITCH_CAN_ID, // pitch 电机反馈 CAN ID
        },
        .controller_setting_init_config = {
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 电机方向不反向，方向由 pitch_sign 控制
            .angle_feedback_source = MOTOR_FEED,          // 角度反馈来自电机自身
            .speed_feedback_source = MOTOR_FEED,          // 速度反馈来自电机自身
        },
    };
    pitch_motor = DMMotorInitWithRange(&config, &dm4310_range);
    DMMotorSetAutoEnableRetry(pitch_motor, 1); // 上电电机比 MCU 晚就绪错过单次 0xFC 时，使能请求期间自动补发直至硬件使能
    DMMotorStop(pitch_motor);
    DMMotorSetCtrlMode(pitch_motor, DM_CTRL_TORQUE); // 串级 PID 计算后以力矩模式下发

    PID_Init_Config_s pitch_angle_cfg = {
        .Kp = pitch_angle_kp,
        .Ki = pitch_angle_ki,
        .Kd = pitch_angle_kd,
        .MaxOut = pitch_angle_max_speed,
        .DeadBand = 0.0f,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .IntegralLimit = pitch_angle_max_speed,
    };
    PIDInit(&pitch_angle_pid, &pitch_angle_cfg);

    PID_Init_Config_s pitch_speed_cfg = {
        .Kp = pitch_speed_kp,
        .Ki = pitch_speed_ki,
        .Kd = pitch_speed_kd,
        .MaxOut = pitch_torque_max,
        .DeadBand = 0.0f,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .IntegralLimit = pitch_torque_max,
    };
    PIDInit(&pitch_speed_pid, &pitch_speed_cfg);

    PitchFilterInit();
}

static void PitchReset(uint8_t online, float angle)
{
    DMMotorStop(pitch_motor);
    DMMotorSetRef(pitch_motor, 0);
    if (online && isfinite(angle))
        pitch_target_angle = angle; // 未使能时目标跟随当前角度，使能瞬间不产生冲击
    else
        pitch_target_angle = 0.0f; // 未收到反馈前不能把无效角度当目标
    PIDReset(&pitch_angle_pid);
    PIDReset(&pitch_speed_pid);
    pitch_angle_pid.Last_Measure = pitch_target_angle;
    PitchCompReset();
#if GIMBAL_BENCH
    pitch_pid_torque = 0;
    last_mouse_remote = 0;
#endif
    pitch_debug_ff = 0.0f;
    pitch_limit_warn = 0;
    pitch_limit_brake = 0;
    pitch_stop_dist = 0.0f;
    pitch_debug_angle_err = 0.0f;
    pitch_debug_speed_err = 0.0f;
    pitch_debug_speed_ref = 0.0f;
    pitch_debug_torque = 0.0f;
    PitchFilterReset();
}

static void PitchUpdatePID(float max_speed, float max_torque)
{
    pitch_angle_pid.Kp = pitch_angle_kp;
    pitch_angle_pid.Ki = pitch_angle_ki;
    pitch_angle_pid.Kd = pitch_angle_kd;
    pitch_angle_pid.MaxOut = max_speed;
    pitch_angle_pid.IntegralLimit = max_speed;
    pitch_speed_pid.Kp = pitch_speed_kp;
    pitch_speed_pid.Ki = pitch_speed_ki;
    pitch_speed_pid.Kd = pitch_speed_kd;
    pitch_speed_pid.MaxOut = max_torque;
    pitch_speed_pid.IntegralLimit = max_torque;
}

// 制动模型独立于实验补偿，避免清零前馈后除零或永久撤力。
PITCH_PARAM float pitch_brake_inertia = 0.0118f;
PITCH_PARAM float pitch_brake_load = 0.47f;
#define BRAKE_J pitch_brake_inertia
#define BRAKE_LOAD pitch_brake_load

static float PitchBrake(float torque, float angle, float velocity, uint8_t brake)
{
    const float a_brake =
        (pitch_brake_torque - BRAKE_LOAD) / BRAKE_J;
    if (a_brake > 1.0f)
    {
        pitch_limit_a_brake = a_brake;
        const float v = fabsf(velocity);
        pitch_stop_dist = (v * v) / (2.0f * a_brake) + v * pitch_limit_delay_s;
        pitch_warn_angle_max = pitch_limit_max - (pitch_stop_dist + pitch_limit_margin);
        pitch_warn_angle_min = pitch_limit_min + (pitch_stop_dist + pitch_limit_margin);
        pitch_limit_warn = angle >= pitch_warn_angle_max || angle <= pitch_warn_angle_min;
        // 只在朝限位运动时判刹车，从限位出发向上/下不误触
        const uint8_t brake_near_max =
            (pitch_limit_max - angle <= pitch_stop_dist) && (velocity > 0.01f);
        const uint8_t brake_near_min =
            (angle - pitch_limit_min <= pitch_stop_dist) && (velocity < -0.01f);
        if (brake || brake_near_max || brake_near_min)
        {
            pitch_limit_brake = 1;
            if (velocity > 0.03f)
                torque = -pitch_brake_torque;
            else if (velocity < -0.03f)
                torque = pitch_brake_torque;
            else
                torque = 0.0f;
        }
        else
        {
            pitch_limit_brake = 0;
        }
    }
    return torque;
}

#if GIMBAL_BENCH
// 上电自动回水平（仅台架上电一次）：到水平后保持出力，手动、视觉或测试源接管后交权。
// 正常控制中 Yaw 手动重触发（yaw_home_trigger）不经过本状态机，Pitch 完全不受影响。
static void PitchHomeBenchGate(uint8_t *permitted, AxisTestInput *test, uint8_t hw_ok,
                               float feedback, float feedback_rate, float angle)
{
    if (pitch_home_state == 4u) return;
    if (pitch_home_auto_enable != 1u || pitch_wave_enable || pitch_ramp_test ||
        pitch_inertia_test || MouseBenchPitchActive() || PitchVisionActive())
    {
        pitch_home_state = 4u;
        return;
    }
    // 回平失败且没有新来源时，不能追逐回平前记录的保持角。
    if (pitch_home_state == 3u)
    {
        *permitted = 0;
        return;
    }
    const uint32_t now = HAL_GetTick();
    uint32_t dt_ms = now - ph_last_ms;
    if (dt_ms == 0u) dt_ms = 1u;
    if (dt_ms > 10u) dt_ms = 10u;
    ph_last_ms = now;

    if (pitch_home_state == 0u)
    {
        *permitted = 0;
        if (!hw_ok || !pitch_imu_online)
            ph_state_ms = now;
        else if (now - ph_state_ms >= 100u)
        {
            ph_target = feedback;
            ph_still_ms = 0;
            ph_state_ms = now;
            pitch_home_state = 1u;
        }
        return;
    }
    // state 1 回正转动 / state 2 水平保持：仍受拨杆停止约束，其余硬件保护与原机械限位保留。
    if (!hw_ok || !pitch_imu_online ||
        (pitch_home_state == 1u && now - ph_state_ms > pitch_home_timeout_ms))
    {
        pitch_home_state = 3u;
        *permitted = 0;
        return;
    }
    if (pitch_home_state == 1u)
    {
        float speed = pitch_home_speed;
        if (!isfinite(speed) || speed < 0.05f) speed = 0.05f;
        if (speed > pitch_angle_max_speed) speed = pitch_angle_max_speed;
        const float diff = -ph_target;
        const float step_max = speed * ((float)dt_ms * 0.001f);
        ph_target += fminf(step_max, fmaxf(-step_max, diff));
    }
    const float offset = feedback - angle;
    ph_target = fminf(pitch_limit_max + offset, fmaxf(pitch_limit_min + offset, ph_target));
    test->mode = TEST_ANGLE;
    test->value = ph_target;
    test->brake = 0;
    *permitted = 1;

    if (pitch_home_state == 1u)
    {
        if (fabsf(feedback) < fmaxf(0.001f, pitch_home_tol) &&
            fabsf(feedback_rate) < fmaxf(0.005f, pitch_home_still_rad_s))
        {
            ph_still_ms += dt_ms;
            if (ph_still_ms >= pitch_home_settle_ms)
                pitch_home_state = 2u;
        }
        else
            ph_still_ms = 0;
    }
}
#endif

void GimbalPitchControl(void)
{
    if (pitch_motor == NULL)
        return;

    // 端点制动使用同一电机帧的位置和速度。
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const DM_Motor_Measure_s sample = pitch_motor->measure;
    __set_PRIMASK(mask);
    const uint8_t online = sample.init_flag &&
                           DaemonIsOnline(pitch_motor->motor_daemon);
    const float raw_angle = sample.total_position; // pitch 原始角度，rad
    const float raw_velocity = sample.velocity;    // pitch 原始速度，rad/s
    const float angle = (float)pitch_sign * (raw_angle - pitch_zero_angle); // 水平为 0、上仰为正的角度，rad
    pitch_actual_angle_deg = angle * 57.29577951f;
    const float velocity = (float)pitch_sign * raw_velocity;                // 同方向的速度，rad/s
#if GIMBAL_BENCH
    // 遥控在线时左上拨优先撤力，包括回平和板内波形。
    const uint8_t ready = PitchImuUpdate(1);
    const uint8_t allowed = BenchOutputAllowed();
    const uint8_t cmd_ok = ready && allowed;
    const float feedback = pitch_imu_angle, feedback_rate = pitch_imu_speed;
    pitch_encoder_online = online && isfinite(angle) && isfinite(velocity);
    pitch_encoder_raw_rad = raw_angle;
    pitch_actual_speed_deg = velocity * PITCH_DEG_PER_RAD;
    pitch_feedback_angle_deg = feedback * PITCH_DEG_PER_RAD;
    pitch_feedback_speed_deg = feedback_rate * PITCH_DEG_PER_RAD;
    if (pitch_encoder_online && pitch_imu_online)
        pitch_imu_diff_deg = remainderf(pitch_actual_angle_deg - pitch_imu_angle_deg, 360.0f);
#else
    if (RobotCMDPitchStopped())
        home_pending = 1;
    const float rate = RobotCMDPitchRate();
    const uint8_t ready = PitchImuUpdate(active);
    const float feedback = pitch_imu_angle, feedback_rate = pitch_imu_speed;
    const uint8_t cmd_ok = ready && RobotCMDPitchPermitted() && isfinite(rate) &&
                           isfinite(feedback) && isfinite(feedback_rate);
#endif
    const uint8_t hw_ok = dm4310_calibrated && online &&
                          isfinite(angle) && isfinite(velocity) && (pitch_sign == 1 || pitch_sign == -1) &&
                          pitch_limit_min < pitch_limit_max && BRAKE_J > 0 &&
#if GIMBAL_BENCH
                          isfinite(BRAKE_J) && isfinite(pitch_brake_torque) &&
                          isfinite(BRAKE_LOAD) && BRAKE_LOAD >= 0 && pitch_brake_torque <= 7 &&
                          pitch_brake_torque - BRAKE_LOAD > BRAKE_J && pitch_torque_max >= pitch_brake_torque &&
                          isfinite(pitch_limit_delay_s) && pitch_limit_delay_s >= 0 &&
                          isfinite(pitch_limit_min) && isfinite(pitch_limit_max) &&
#endif
                          isfinite(pitch_angle_max_speed) && pitch_angle_max_speed > 0 &&
                          isfinite(pitch_torque_max) && pitch_torque_max > 0;
    uint8_t permitted = hw_ok && cmd_ok;
#if GIMBAL_BENCH
    pitch_actual_torque = pitch_sign * sample.torque;
    pitch_actual_angle = angle;
    pitch_actual_speed = velocity;
    AxisTestInput test = PitchTestUpdate(permitted, angle, velocity, feedback);
    permitted = permitted && test.mode != TEST_IDLE;
    if (allowed)
        PitchHomeBenchGate(&permitted, &test, hw_ok, feedback, feedback_rate, angle);
    else if (pitch_home_state == 1u || pitch_home_state == 2u)
        pitch_home_state = 4u; // 停止后丢弃旧回平目标
#endif
#if !GIMBAL_BENCH
    uint8_t mouse_pitch_act = 0;
    float mouse_pitch_step = 0.f;
#if WHEELLEG_REMOTE_MODE == WHEELLEG_REMOTE_DBUS
    // 在 !permitted 早退之前调用以便门控关闭时清空余账；正式鼠标增量不经 RobotCMDPitchRate。
    mouse_pitch_step = RobotCMDPitchMouseStep(0.002f, permitted, &mouse_pitch_act);
#endif
#endif
    if (!permitted || !active)
    {
        active = permitted;
        PitchReset(online, feedback);
#if GIMBAL_BENCH
        PitchObserve();
#else
        if (permitted)
        {
            // 水平目标先投影至机械可达范围。重连不追旧目标。
            const float offset = feedback - angle;
            if (home_pending)
                pitch_target_angle = fminf(pitch_limit_max + offset,
                                          fmaxf(pitch_limit_min + offset, 0.f));
            home_pending = 0;
            PitchFilterPrime(feedback_rate);
            pitch_speed_pid.Last_Measure = feedback_rate;
        }
#endif
        return;
    }

#if GIMBAL_BENCH
    const float max_speed = fminf(20.94f, pitch_angle_max_speed);
    const float max_torque = fminf(7, pitch_torque_max);
#else
    const float max_speed = fabsf(pitch_angle_max_speed);
    const float max_torque = fabsf(pitch_torque_max);
#endif
    PitchUpdatePID(max_speed, max_torque);
#if GIMBAL_BENCH
    pitch_angle_pid.IntegralLimit = fminf(max_speed, fmaxf(0, pitch_angle_i_max));
    pitch_angle_pid.Derivative_LPF_RC = fmaxf(0, pitch_angle_d_tau);
    if (pitch_angle_pid.Derivative_LPF_RC > 0)
        pitch_angle_pid.Improve |= PID_DerivativeFilter;
    else
        pitch_angle_pid.Improve &= ~PID_DerivativeFilter;
    pitch_speed_pid.IntegralLimit = fminf(max_torque, fmaxf(0, pitch_speed_i_max));
    pitch_speed_pid.Derivative_LPF_RC = fmaxf(0, pitch_speed_d_tau);
    if (pitch_speed_pid.Derivative_LPF_RC > 0)
        pitch_speed_pid.Improve |= PID_DerivativeFilter;
    else
        pitch_speed_pid.Improve &= ~PID_DerivativeFilter;
#else
    pitch_speed_pid.Derivative_LPF_RC = 0.001f;
    pitch_speed_pid.Improve |= PID_DerivativeFilter;
#endif
    float speed_ref = 0, torque = 0, ff_torque = 0;
    // 仅有效的轨迹源提供导数。正式遥控和鼠标只更新角度目标。
    float target_rate = NAN, target_acc = NAN;
    uint8_t brake = 0;
#if GIMBAL_BENCH
    brake = test.brake;
    if (test.mode != TEST_REMOTE)
        last_mouse_remote = 0;
    if (test.mode == TEST_INERTIA || test.mode == TEST_RAMP)
    {
        pitch_target_angle = feedback;
        torque = test.value;
    }
    else
#endif
    {
#if GIMBAL_BENCH
        if (test.mode == TEST_SPEED)
        {
            pitch_target_angle = feedback;
            speed_ref = fmaxf(-max_speed, fminf(test.value, max_speed));
        }
        else
#endif
        {
#if GIMBAL_BENCH
            if (test.mode == TEST_REMOTE)
            {
                if (!last_mouse_remote)
                    pitch_target_angle = feedback;
                pitch_target_angle += test.value; // 余量池本拍角度增量，机械限位沿用下方 clamp
                last_mouse_remote = 1;
            }
            else if (test.mode == TEST_ANGLE)
                pitch_target_angle = test.value;
            else
                pitch_target_angle += RobotCMDPitchRate() * 0.002f;
#elif WHEELLEG_REMOTE_MODE == WHEELLEG_REMOTE_DBUS
            // 鼠标激活时累加余量池本拍角度增量（切入首拍增量为 0，保留 home_pending/复位锚定目标不跳变）
            pitch_target_angle += mouse_pitch_act ? mouse_pitch_step : rate * 0.002f;
#else
            pitch_target_angle += rate * 0.002f;
#endif
            // 把机械剩余行程投影到当前外环坐标，避免拿对地角直接与机械端点比较。
            const float offset = feedback - angle;
            pitch_target_angle = fminf(pitch_limit_max + offset,
                                       fmaxf(pitch_limit_min + offset, pitch_target_angle));
            speed_ref = PIDCalculate(&pitch_angle_pid, feedback, pitch_target_angle);
#if GIMBAL_BENCH
            // 机械端点截断后原轨迹导数失效，同时禁止目标速度和加速度前馈。
            if (test.mode != TEST_ANGLE || pitch_target_angle != test.value)
                pitch_motion_valid = 0;
            if (pitch_motion_valid)
            {
                target_rate = pitch_motion_rate;
                target_acc = pitch_motion_acc;
            }
#endif
            speed_ref = PitchRateFF(speed_ref, target_rate, max_speed);
        }
        const float filtered = PitchFilter(feedback_rate);
        torque = PIDCalculate(&pitch_speed_pid, filtered, speed_ref);
#if GIMBAL_BENCH
        pitch_feedback_speed_deg = filtered * PITCH_DEG_PER_RAD;
        pitch_pid_torque = torque;
#endif
        // 重力看对地姿态，摩擦和保护看电机相对运动。纯编码器对照允许 IMU 离线。
        ff_torque = PitchComp(pitch_imu_online ? pitch_imu_angle : angle, velocity, speed_ref, target_acc);
        torque += ff_torque;
    }

    pitch_debug_angle_err = pitch_target_angle - feedback;
    if (!isfinite(torque))
    {
        active = 0;
        PitchReset(online, feedback);
        return;
    }
    torque = PitchBrake(torque, angle, velocity, brake);
#if GIMBAL_BENCH
    PitchStatsUpdate(pitch_debug_angle_err * PITCH_DEG_PER_RAD, angle * PITCH_DEG_PER_RAD,
                     pitch_limit_warn, pitch_limit_brake);
#endif
    // 在电机原始坐标比较端点，避免 -2.12081 减零后舍入为 -0.5611899，漏掉下限。
    const float raw_upper = pitch_zero_angle + pitch_sign * pitch_limit_max;
    const float raw_lower = pitch_zero_angle + pitch_sign * pitch_limit_min;
    if (!isfinite(torque) || !isfinite(max_torque) ||
        (pitch_sign * (raw_angle - raw_upper) >= 0 && torque > 0) ||
        (pitch_sign * (raw_angle - raw_lower) <= 0 && torque < 0))
        torque = 0;
    torque = fmaxf(-max_torque, fminf(torque, max_torque));
    /* 先更新目标，避免重新使能时发送旧力矩。 */
    DMMotorSetRef(pitch_motor, (float)pitch_sign * torque);
    DMMotorEnable(pitch_motor);

    pitch_debug_speed_ref = speed_ref;
#if GIMBAL_BENCH
    pitch_debug_speed_err = speed_ref - pitch_feedback_speed_deg / PITCH_DEG_PER_RAD;
#else
    pitch_debug_speed_err = speed_ref - feedback_rate;
#endif
    pitch_debug_torque = (float)pitch_sign * torque;
    pitch_debug_ff = (float)pitch_sign * ff_torque;
#if GIMBAL_BENCH
    PitchObserve();
#endif
}
