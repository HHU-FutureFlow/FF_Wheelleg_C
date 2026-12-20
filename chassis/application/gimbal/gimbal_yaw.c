#include "gimbal_yaw.h"
#include "robot_def.h"
#include "dm4310_config.h"
#include "chassis_command.h"
#include <math.h>
#if GIMBAL_BENCH
#include "yaw_test.h"
#endif

// UNTESTED。核对线束与机械范围后填写上下限和零点，闭环参数由台架整定。
volatile float yaw_zero_angle = 1.04429f;
volatile int8_t yaw_sign = 1;
volatile float yaw_limit_min = -3.14f;
volatile float yaw_limit_max = 3.14f;
volatile float yaw_angle_kp = 2.0f;
volatile float yaw_angle_ki = 0;
volatile float yaw_angle_kd = 0;
volatile float yaw_speed_kp = 0.5f;
volatile float yaw_speed_ki = 0;
volatile float yaw_speed_kd = 0;
volatile float yaw_speed_max = 1.0f;
volatile float yaw_torque_max = 10.0f;
volatile float yaw_target_angle;
volatile float yaw_speed_ref;
volatile float yaw_torque;
volatile DM_Motor_Measure_s yaw_motor_feedback;

static DMMotorInstance *yaw_motor;
static PIDInstance angle_pid, speed_pid;
static uint8_t active;

void GimbalYawInit(void)
{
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
    yaw_torque = yaw_speed_ref = 0;
}

void GimbalYawControl(void)
{
    yaw_motor_feedback = yaw_motor->measure;
    float rate = 0;
    const float angle = yaw_sign * (yaw_motor->measure.total_position - yaw_zero_angle);
    const float speed = yaw_sign * yaw_motor->measure.velocity;
    uint8_t permitted = ChassisYawCommand(&rate) && dm4310_calibrated &&
        yaw_motor->measure.init_flag && DaemonIsOnline(yaw_motor->motor_daemon) &&
        isfinite(angle) && isfinite(speed) && yaw_limit_min < yaw_limit_max &&
        isfinite(yaw_speed_max) && yaw_speed_max > 0 &&
        isfinite(yaw_torque_max) && yaw_torque_max > 0 && (yaw_sign == 1 || yaw_sign == -1);
#if GIMBAL_BENCH
    AxisTestInput test = YawTestUpdate(permitted, angle, speed);
    permitted = permitted && test.mode != TEST_IDLE;
#endif
    if (!permitted || !active)
    {
        active = permitted;
        YawReset(isfinite(angle) ? angle : 0);
        return;
    }

    angle_pid.Kp = yaw_angle_kp;
    angle_pid.Ki = yaw_angle_ki;
    angle_pid.Kd = yaw_angle_kd;
    angle_pid.MaxOut = angle_pid.IntegralLimit = yaw_speed_max;
    speed_pid.Kp = yaw_speed_kp;
    speed_pid.Ki = yaw_speed_ki;
    speed_pid.Kd = yaw_speed_kd;
    speed_pid.MaxOut = speed_pid.IntegralLimit = yaw_torque_max;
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
            yaw_target_angle = angle;
            yaw_speed_ref = fminf(yaw_speed_max, fmaxf(-yaw_speed_max, test.value));
        }
        else
#endif
        {
#if GIMBAL_BENCH
            if (test.mode == TEST_STEP || test.mode == TEST_SINE)
                yaw_target_angle = test.value;
            else
#endif
                yaw_target_angle += rate * 0.002f;
            yaw_target_angle = fmaxf(yaw_limit_min, fminf(yaw_limit_max, yaw_target_angle));
            yaw_speed_ref = PIDCalculate(&angle_pid, angle, yaw_target_angle);
        }
        torque = PIDCalculate(&speed_pid, speed, yaw_speed_ref);
    }

    if (!isfinite(torque) || (angle >= yaw_limit_max && torque > 0) ||
        (angle <= yaw_limit_min && torque < 0))
    {
        YawReset(angle);
        return;
    }
    yaw_torque = yaw_sign * fminf(yaw_torque_max, fmaxf(-yaw_torque_max, torque));
    DMMotorSetRef(yaw_motor, yaw_torque);
    DMMotorEnable(yaw_motor);
}
