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
PITCH_PARAM float pitch_angle_kp = 10.0f;
PITCH_PARAM float pitch_angle_ki = 0.0f;          // 角度环 Ki
PITCH_PARAM float pitch_angle_kd = 0.0f;          // 角度环 Kd
PITCH_PARAM float pitch_speed_kp = 0.5f;
PITCH_PARAM float pitch_speed_ki = 0.021f;
PITCH_PARAM float pitch_speed_kd = 0.0021f;
PITCH_PARAM float pitch_angle_max_speed = 2.0f;   // 外环输出限幅，rad/s
#if GIMBAL_BENCH
volatile uint8_t pitch_bench_run = 0; // 台架 EP 启停：1=允许出力，0=撤力（替代遥控授权）
#endif
#if GIMBAL_BENCH
PITCH_PARAM float pitch_torque_max = 7.0f;
#else
PITCH_PARAM float pitch_torque_max = 2.0f; // N·m
#endif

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
    PitchAlignmentUpdate(pitch_bench_run, pitch_encoder_online, pitch_target_angle_deg,
                         pitch_actual_angle_deg, pitch_actual_speed);
}
#endif

static uint8_t active;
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
    // 台架：EP 启停开关直接授权，遥控器/SW0 不参与，遥控器可关机。
    const uint8_t ready = PitchImuUpdate(pitch_bench_run);
    if (!ready)
        pitch_bench_run = 0; // 失效或运行中切源需重新授权，不在恢复瞬间追赶旧目标
    const uint8_t cmd_ok = ready && pitch_bench_run == 1u;
    const float feedback = pitch_angle_source ? pitch_imu_angle : angle;
    const float feedback_rate = pitch_speed_source ? pitch_imu_speed : velocity;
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
    uint8_t permitted = dm4310_calibrated && online && cmd_ok &&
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
#if GIMBAL_BENCH
    pitch_actual_torque = pitch_sign * sample.torque;
    pitch_actual_angle = angle;
    pitch_actual_speed = velocity;
    AxisTestInput test = PitchTestUpdate(permitted, angle, velocity, feedback);
    permitted = permitted && test.mode != TEST_IDLE;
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
    uint8_t brake = 0;
#if GIMBAL_BENCH
    brake = test.brake;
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
            if (test.mode == TEST_ANGLE)
                pitch_target_angle = test.value;
            else
                pitch_target_angle += RobotCMDPitchRate() * 0.002f;
#else
            pitch_target_angle += rate * 0.002f;
#endif
            // 把机械剩余行程投影到当前外环坐标，避免拿对地角直接与机械端点比较。
            const float offset = feedback - angle;
            pitch_target_angle = fminf(pitch_limit_max + offset,
                                       fmaxf(pitch_limit_min + offset, pitch_target_angle));
            speed_ref = PIDCalculate(&pitch_angle_pid, feedback, pitch_target_angle);
        }
        const float filtered = PitchFilter(feedback_rate);
        torque = PIDCalculate(&pitch_speed_pid, filtered, speed_ref);
#if GIMBAL_BENCH
        pitch_feedback_speed_deg = filtered * PITCH_DEG_PER_RAD;
        pitch_pid_torque = torque;
#endif
        // 重力看对地姿态，摩擦和保护看电机相对运动。纯编码器对照允许 IMU 离线。
        ff_torque = PitchComp(pitch_imu_online ? pitch_imu_angle : angle, velocity, speed_ref);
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
