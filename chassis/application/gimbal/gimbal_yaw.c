#include "robot_def.h"
#include "gimbal_yaw.h"
#include "dm4310_config.h"
#include "chassis_command.h"
#include <math.h>
#if GIMBAL_BENCH
#include "yaw_test.h"
#include "gimbal_imu_rx.h"
#include "yaw_alignment.h"
#include "yaw_compensation.h"
#endif

// 对正车头时的输出轴绝对位置，rad。滑环允许连续旋转。
volatile float yaw_zero_angle = 1.04429f;
volatile int8_t yaw_sign = 1;
#if GIMBAL_BENCH
// 2026-12-21 编码器台架末次实测，换件后须按当前反馈源复测振荡。
volatile float yaw_angle_kp = 12.0f;
#else
volatile float yaw_angle_kp = 2.0f;
#endif
volatile float yaw_angle_ki = 0;
volatile float yaw_angle_kd = 0;
#if GIMBAL_BENCH
volatile float yaw_speed_kp = 1.26f; // 台架标定 2026-12-21：0.5→1.26，配合摩擦前馈消稳态差
volatile float yaw_speed_ki = 1.0f;  // 台架标定：消平台下滑，配合 i_max=1 防死区积大慢波
volatile float yaw_speed_kd = 0.001f; // 台架上限 0.01，超过即振
#else
volatile float yaw_speed_kp = 0.5f;
volatile float yaw_speed_ki = 0;
volatile float yaw_speed_kd = 0;
#endif
#if GIMBAL_BENCH
volatile float yaw_speed_max = 20.94f;
#else
volatile float yaw_speed_max = 1.0f;
#endif
#if GIMBAL_BENCH
volatile float yaw_torque_max = 7.0f;
#else
volatile float yaw_torque_max = 10.0f;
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

void GimbalYawInit(void)
{
    YawPositionReset();
    active = 0;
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
    angle_pid.Last_Measure = angle;
#if GIMBAL_BENCH
    YawCompReset();
    yaw_pid_torque = yaw_angle_err = yaw_speed_err = 0;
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
    const float feedback_rate = yaw_speed_source ? yaw_imu_speed : speed;
    yaw_feedback_angle_deg = feedback * 57.29577951f;
    yaw_feedback_speed_deg = feedback_rate * 57.29577951f;
    const uint8_t cmd_ok = yaw_bench_run == 1u;
#else
    const float feedback = angle, feedback_rate = speed;
    const uint8_t cmd_ok = ChassisYawCommand(&rate);
#endif
    uint8_t permitted = located && cmd_ok &&
        isfinite(yaw_speed_max) && yaw_speed_max > 0 &&
        isfinite(yaw_torque_max) && yaw_torque_max > 0;
#if GIMBAL_BENCH
    yaw_actual_torque = sign * sample.torque;
    yaw_actual_speed = speed;
    yaw_actual_speed_deg = speed * 57.29577951f;
    AxisTestInput test = YawTestUpdate(permitted, angle, speed, feedback);
    permitted = permitted && test.mode != TEST_IDLE;
#endif
    if (!permitted || !active)
    {
        active = permitted;
        YawReset(isfinite(feedback) ? feedback : 0);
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
#endif
    float torque;
#if GIMBAL_BENCH
    if (test.mode == TEST_RAMP || test.mode == TEST_INERTIA)
    {
        yaw_target_angle = angle;
        yaw_speed_ref = 0;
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
        }
        torque = PIDCalculate(&speed_pid, feedback_rate, yaw_speed_ref);
#if GIMBAL_BENCH
        yaw_angle_err = yaw_target_angle - feedback;
        yaw_speed_err = yaw_speed_ref - feedback_rate;
        yaw_pid_torque = torque;
        yaw_debug_ff = YawComp(angle, speed, yaw_speed_ref);
        torque += yaw_debug_ff;
#endif
    }

    if (!isfinite(torque))
    {
        YawReset(feedback);
        return;
    }
    yaw_torque = sign * fminf(max_torque, fmaxf(-max_torque, torque));
    yaw_target_angle_deg = yaw_target_angle * 57.29577951f;
    DMMotorSetRef(yaw_motor, yaw_torque);
    DMMotorEnable(yaw_motor);
}
