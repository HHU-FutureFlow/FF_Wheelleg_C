#include "robot_def.h"
#include "gimbal_yaw.h"
#include "dm4310_config.h"
#include "chassis_command.h"
#include <math.h>
#if GIMBAL_BENCH
#include "yaw_test.h"
#include "yaw_alignment.h"
#endif
#include "gimbal_imu_rx.h"
#include "yaw_compensation.h"

// 对正车头时的输出轴绝对位置，rad。滑环允许连续旋转。
YAW_PARAM float yaw_zero_angle = 1.04429f;
YAW_PARAM int8_t yaw_sign = 1;
// 2026-12-22 8 Hz、±0.10 rad 台架验收，角度 Kp 8.03→9。验收临时限矩 3 N·m，台架默认仍为 7。
YAW_PARAM float yaw_angle_kp = 9.f;

YAW_PARAM float yaw_angle_ki = 0;
YAW_PARAM float yaw_angle_kd = 0;
YAW_PARAM float yaw_speed_kp = 0.74f; // 2026-12-22 速度 PID 从 0.807/0.047/0.002 调至 0.74/0.18/0.0005
YAW_PARAM float yaw_speed_ki = 0.18f;
YAW_PARAM float yaw_speed_kd = 0.0005f;

YAW_PARAM float yaw_speed_max = 8.f;

#if GIMBAL_BENCH
YAW_PARAM float yaw_torque_max = 7.0f;
#else
YAW_PARAM float yaw_torque_max = 3.0f; // 2026-12-22 8 Hz 验收使用 3 N·m，正式版沿用该限制
#endif
volatile float yaw_target_angle;
volatile float yaw_target_angle_deg; // 度数镜像，仅供 EP 显示/准度核对
volatile float yaw_speed_ref;
volatile float yaw_torque;
#if GIMBAL_BENCH
volatile uint8_t yaw_bench_run = 0; // 台架 EP 启停：1=允许出力，0=撤力（替代遥控/CANComm 授权）
#endif
volatile DM_Motor_Measure_s yaw_motor_feedback;

static DMMotorInstance *yaw_motor;
static PIDInstance angle_pid, speed_pid;
static uint8_t active;
#if !GIMBAL_BENCH
static uint8_t home_pending;
#endif

void GimbalYawInit(void)
{
    YawPositionReset();
    active = 0;
#if !GIMBAL_BENCH
    home_pending = 1;
#endif
    Motor_Init_Config_s cfg = {
        .can_init_config = {.can_handle = &hcan1, .tx_id = 6, .rx_id = 6},
        .controller_setting_init_config = {
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .angle_feedback_source = MOTOR_FEED, .speed_feedback_source = MOTOR_FEED}
    };
    yaw_motor = DMMotorInitWithRange(&cfg, &dm4310_range);
    DMMotorStop(yaw_motor);
    DMMotorSetCtrlMode(yaw_motor, DM_CTRL_TORQUE);
    PID_Init_Config_s pid = {.Improve = PID_Integral_Limit | PID_Trapezoid_Intergral |
                                         PID_Derivative_On_Measurement,
                             .MaxOut = yaw_speed_max, .IntegralLimit = yaw_speed_max};
    PIDInit(&angle_pid, &pid);
    pid.MaxOut = pid.IntegralLimit = yaw_torque_max;
    PIDInit(&speed_pid, &pid);
}

static void YawReset(float angle)
{
    DMMotorStop(yaw_motor);
    DMMotorSetRef(yaw_motor, 0);
    PIDReset(&angle_pid);
    PIDReset(&speed_pid);
    yaw_target_angle = angle;
    yaw_target_angle_deg = yaw_target_angle * 57.29577951f;
    yaw_torque = yaw_speed_ref = 0;
    YawRateFFReset();
    YawCompReset();
#if GIMBAL_BENCH
    yaw_speed_ref_deg = 0;
#endif
    angle_pid.Last_Measure = angle;
#if GIMBAL_BENCH
    yaw_pid_torque = yaw_angle_err = yaw_angle_err_deg = yaw_speed_err = 0;
#endif
}

void GimbalYawControl(void)
{
    // 使用同一帧的位置、展开角和速度，避免 CAN 中断在量程回绕处拆开读数。
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const DM_Motor_Measure_s sample = yaw_motor->measure;
    __set_PRIMASK(mask);
    yaw_motor_feedback = sample;
    float rate = 0;
    const int8_t sign = yaw_sign;
    const float speed = sign * sample.velocity;
    const uint8_t online = sample.init_flag && DaemonIsOnline(yaw_motor->motor_daemon);
    // SW0 撤力期间仍需跟踪手动旋转，只有电机反馈失效才中断定位。
    const uint8_t located = YawPositionUpdate(online && dm4310_calibrated && isfinite(speed),
        sample.position, sample.total_position, yaw_zero_angle, sign);
    const float angle = yaw_actual_angle;
#if GIMBAL_BENCH
    // 台架：EP 启停开关直接授权，遥控器/SW0/CANComm 不参与，遥控器可关机。
    const float feedback = yaw_angle_source ? YawAlignedImuAngle() : angle;
    const float feedback_rate = yaw_speed_source ? yaw_imu_speed_filtered : speed;
    yaw_feedback_angle_deg = feedback * 57.29577951f;
    yaw_feedback_speed_deg = feedback_rate * 57.29577951f;
    const uint8_t cmd_ok = yaw_bench_run == 1u;
#else
    // 航向只取云台 IMU，不使用底盘 INS。编码器只提供车头偏角和机械速度。
    const float feedback = yaw_imu_angle, feedback_rate = yaw_imu_speed_filtered;
    uint8_t park;
    const uint8_t cmd_ok = ChassisYawCommand(&rate, &park);
    if (park)
        home_pending = 1;
    if (gimbal_imu_restarted)
        active = 0;
#endif
    uint8_t permitted = located && cmd_ok &&
        isfinite(yaw_speed_max) && yaw_speed_max > 0 &&
        isfinite(yaw_torque_max) && yaw_torque_max > 0;
#if GIMBAL_BENCH
    yaw_actual_torque = sign * sample.torque;
    yaw_actual_speed = speed;
    yaw_actual_speed_deg = speed * 57.29577951f;
    AxisTestInput test = YawTestUpdate(permitted, angle, speed, feedback);
    const uint8_t speed_source = yaw_speed_source;
    const uint8_t rate_ready = (test.mode == TEST_ANGLE || test.mode == TEST_REMOTE) &&
        (gimbal_imu_online || (!yaw_angle_source && !yaw_speed_source));
    if (!rate_ready)
        YawRateFFReset();
    permitted = permitted && test.mode != TEST_IDLE;
#else
    const uint8_t speed_source = 1;
    permitted = permitted && gimbal_imu_online && isfinite(feedback) &&
                isfinite(feedback_rate) && isfinite(rate);
#endif
    if (!permitted || !active)
    {
        active = permitted;
        YawReset(isfinite(feedback) ? feedback : 0);
#if !GIMBAL_BENCH
        if (permitted)
        {
            // SW0 首次使能沿最短路径对准车头。普通掉线重接仅锚定当前姿态。
            if (home_pending)
                yaw_target_angle = feedback - yaw_relative_angle;
            home_pending = 0;
            yaw_target_angle_deg = yaw_target_angle * 57.29577951f;
            speed_pid.Last_Measure = feedback_rate;
            YawRateFFUpdate(yaw_target_angle, 3u);
        }
#endif
        return;
    }

#if GIMBAL_BENCH
    const float max_speed = fminf(yaw_speed_max, 20.94f);
    const float max_torque = fminf(yaw_torque_max, 7);
#else
    const float max_speed = yaw_speed_max, max_torque = yaw_torque_max;
#endif
    angle_pid.Kp = yaw_angle_kp;
    angle_pid.Ki = yaw_angle_ki;
    angle_pid.Kd = yaw_angle_kd;
    angle_pid.MaxOut = angle_pid.IntegralLimit = max_speed;
    speed_pid.Kp = yaw_speed_kp;
    speed_pid.Ki = yaw_speed_ki;
    speed_pid.Kd = yaw_speed_kd;
    speed_pid.MaxOut = speed_pid.IntegralLimit = max_torque;
#if GIMBAL_BENCH
    angle_pid.IntegralLimit = fminf(max_speed, fmaxf(0, yaw_angle_i_max));
    angle_pid.Derivative_LPF_RC = fmaxf(0, yaw_angle_d_tau);
    if (angle_pid.Derivative_LPF_RC > 0)
        angle_pid.Improve |= PID_DerivativeFilter;
    else
        angle_pid.Improve &= ~PID_DerivativeFilter;
    speed_pid.IntegralLimit = fminf(max_torque, fmaxf(0, yaw_speed_i_max));
    speed_pid.Derivative_LPF_RC = fmaxf(0, yaw_speed_d_tau);
    if (speed_pid.Derivative_LPF_RC > 0)
        speed_pid.Improve |= PID_DerivativeFilter;
    else
        speed_pid.Improve &= ~PID_DerivativeFilter;
#else
    speed_pid.IntegralLimit = 1.f;
#endif
    float torque;
#if GIMBAL_BENCH
    if (test.mode == TEST_RAMP || test.mode == TEST_INERTIA)
    {
        yaw_target_angle = angle;
        yaw_speed_ref = 0;
        YawCompReset();
        torque = test.value;
    }
    else
#endif
    {
#if GIMBAL_BENCH
        if (test.mode == TEST_SPEED)
        {
            yaw_target_angle = feedback;
            yaw_speed_ref = fminf(max_speed, fmaxf(-max_speed, test.value));
        }
        else
#endif
        {
#if GIMBAL_BENCH
            if (test.mode == TEST_ANGLE)
                yaw_target_angle = test.value;
            else
#endif
                yaw_target_angle += rate * 0.002f;
            yaw_speed_ref = PIDCalculate(&angle_pid, feedback, yaw_target_angle);
#if GIMBAL_BENCH
            if (rate_ready)
#endif
            {
#if GIMBAL_BENCH
                const uint8_t source = (yaw_angle_source != 0) | ((yaw_speed_source != 0) << 1);
#else
                const uint8_t source = 3u; // IMU 双环
#endif
                yaw_speed_ref += YawRateFFUpdate(yaw_target_angle, source);
                if (isfinite(yaw_speed_ref))
                    yaw_speed_ref = fmaxf(-max_speed, fminf(max_speed, yaw_speed_ref));
            }
        }
        torque = PIDCalculate(&speed_pid, feedback_rate, yaw_speed_ref);
#if GIMBAL_BENCH
        yaw_angle_err = yaw_target_angle - feedback;
        yaw_angle_err_deg = yaw_angle_err * 57.29577951f;
        yaw_speed_err = yaw_speed_ref - feedback_rate;
        yaw_pid_torque = torque;
#endif
        yaw_debug_ff = YawComp(angle, speed, yaw_speed_ref);
        yaw_debug_ff += YawAngleFeedforward(yaw_imu_angle_deg * 0.01745329252f,
                                             yaw_speed_ref, gimbal_imu_online);
        torque += yaw_debug_ff;
        torque += YawLesoUpdate(feedback_rate, speed_source, gimbal_imu_online);
    }

#if GIMBAL_BENCH
    yaw_speed_ref_deg = yaw_speed_ref * 57.29577951f;
#endif
    if (!isfinite(torque))
    {
        active = 0;
        YawReset(feedback);
        return;
    }
    const float applied = fminf(max_torque, fmaxf(-max_torque, torque));
    // 饱和时各项贡献不可分，丢弃本次预测，下一拍重新对齐。
    if (applied != torque)
        YawLesoReset();
    else
        YawLesoRecord(applied, yaw_debug_ff);
    yaw_torque = sign * applied;
    yaw_target_angle_deg = yaw_target_angle * 57.29577951f;
    DMMotorSetRef(yaw_motor, yaw_torque);
    DMMotorEnable(yaw_motor);
}
