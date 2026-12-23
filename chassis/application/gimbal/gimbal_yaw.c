#include "robot_def.h"
#include "gimbal_yaw.h"
#include "dm4310_config.h"
#include "chassis_command.h"
#include "yaw_ctrl.h"
#include <math.h>
#if GIMBAL_BENCH
#include "yaw_test.h"
#include "yaw_compensation.h"
#endif

// 对正车头时的输出轴绝对位置，rad。滑环允许连续旋转。
volatile float yaw_zero_angle = 1.04429f;
volatile int8_t yaw_sign = 1;
volatile float yaw_angle_kp = 2.0f;
volatile float yaw_angle_ki = 0;
volatile float yaw_angle_kd = 0;
volatile float yaw_speed_kp = 0.5f;
volatile float yaw_speed_ki = 0;
volatile float yaw_speed_kd = 0;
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
volatile float yaw_speed_ref;
volatile float yaw_torque;
volatile DM_Motor_Measure_s yaw_motor_feedback;

static DMMotorInstance *yaw_motor;
static PIDInstance angle_pid, speed_pid;
static uint8_t active;

/* ===== 新控制器（LQR + ESO + bias）参数：全是 volatile 全局，EP 可在线改 ===== */
volatile float yaw_J = 0.005f;            // 转动惯量，kg·m^2（2026-12-23 台架整定）
volatile float yaw_B = 1.1f;              // 等效粘性阻尼，N·m·s/rad（2026-12-23 台架估：正弦+速度方波）
volatile float yaw_tau_c = 0.0f;          // 库仑摩擦幅值，N·m（ESO 开启时不叠加）
volatile float yaw_omega_s = 0.05f;       // 库仑摩擦平滑速度，rad/s
volatile float yaw_k_theta = 8.0f;        // 角度误差增益，N·m/rad（2026-12-23 台架整定）
volatile float yaw_k_omega = 1.0f;        // 角速度误差增益，N·m/(rad/s)（2026-12-23 台架整定，2.0 失稳）
volatile float yaw_k_i = 0.0f;            // 角度误差积分增益，N·m/(rad·s)
volatile float yaw_i_limit = 0.0f;        // 角度误差积分限幅，rad·s（0=不限）
volatile float yaw_theta_deadband = 0.0f; // 角度误差死区，rad（0=不用）
volatile float yaw_eso_w0 = 20.0f;        // ESO 带宽，rad/s（0=ESO 关闭；2026-12-23 台架整定）
volatile float yaw_eso_gain = 1.0f;       // ESO 补偿增益 k_eso（0~1）
volatile float yaw_eso_limit = 2.0f;      // ESO 补偿限幅，N·m（0=不限）
volatile float yaw_bias_ki = 0.0f;        // bias 积分增益，1/s
volatile float yaw_bias_limit = 0.0f;     // bias 限幅，N·m（0=不限）
volatile float yaw_bias_alpha = 0.2f;     // 测量力矩低通系数 0~1

/* 调试镜像（yaw_dbg_*）定义在 debug_mode/yaw_test.c，只台架固件编入。 */

static YawCtrlState_t yaw_ctrl_state; // 三个模块的运行状态
static YawCtrlConfig_t yaw_ctrl_cfg;  // 三个模块的配置（每拍从上面 volatile 拷）

#if GIMBAL_BENCH
static float ref_prev_theta;         // 上一拍参考角（角度波形数值微分用），rad
static float ref_prev_omega;         // 上一拍参考角速度（算参考角加速度用），rad/s
static uint8_t ref_prev_valid;       // 0=还没上一拍
static uint8_t ref_prev_omega_valid; // 0=还没上一拍参考角速度
static GimbalTestMode_e last_test_mode; // 上一次测试模式（切模式时清微分状态）
#endif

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
    YawCtrl_Init(&yaw_ctrl_state, 0.0f, 0.0f); // 新控制器初始化（首帧反馈来了会再同步一次）
}

static void YawReset(float angle)
{
    DMMotorStop(yaw_motor);
    DMMotorSetRef(yaw_motor, 0);
    PIDReset(&angle_pid);
    PIDReset(&speed_pid);
    yaw_target_angle = angle;
    yaw_torque = yaw_speed_ref = 0;
    angle_pid.Last_Measure = angle;
    YawCtrl_Reset(&yaw_ctrl_state, isfinite(angle) ? angle : 0.0f, 0.0f); // 新控制器复位
#if GIMBAL_BENCH
    YawCompReset();
    yaw_pid_torque = yaw_angle_err = yaw_speed_err = 0;
    ref_prev_valid = 0; // 数值微分历史清掉
    ref_prev_omega_valid = 0;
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
    const float speed = sign * sample.velocity; // 实测角速度（轴方向），rad/s
    const float tau_meas = sign * sample.torque; // 实测力矩（轴方向），N·m
    const uint8_t online = sample.init_flag && DaemonIsOnline(yaw_motor->motor_daemon);
    // SW0 撤力期间仍需跟踪手动旋转，只有电机反馈失效才中断定位。
    const uint8_t located = YawPositionUpdate(online && dm4310_calibrated && isfinite(speed),
        sample.position, sample.total_position, yaw_zero_angle, sign);
    const float angle = yaw_actual_angle;
    uint8_t permitted = located && ChassisYawCommand(&rate) &&
        isfinite(yaw_speed_max) && yaw_speed_max > 0 &&
        isfinite(yaw_torque_max) && yaw_torque_max > 0;
#if GIMBAL_BENCH
    yaw_actual_torque = tau_meas;
    yaw_actual_speed = speed;
    AxisTestInput test = YawTestUpdate(permitted, angle, speed);
    permitted = permitted && test.mode != TEST_IDLE;
#endif
    if (!permitted || !active)
    {
        active = permitted;
        YawReset(isfinite(angle) ? angle : 0);
        return;
    }

#if GIMBAL_BENCH
    const float max_speed = fminf(yaw_speed_max, 20.94f); // 台架速度上限（给速度波形裁剪用），rad/s
    const float max_torque = fminf(yaw_torque_max, 7);    // 台架力矩上限，N·m
#else
    (void)yaw_speed_max;                    // 正式版不用（rate 已在指令层限 ±1），rad/s
    const float max_torque = yaw_torque_max; // 正式力矩上限，N·m
#endif

    /* ===== 新控制器：LQR + ESO + bias（替代原来的角度/速度串级 PID） ===== */
    float theta_ref = angle; // 参考角度，rad
    float omega_ref = 0.0f;  // 参考角速度，rad/s
    float alpha_ref = 0.0f;  // 参考角加速度，rad/s^2
    float torque = 0.0f;     // 本拍要下发的力矩（轴方向），N·m

#if GIMBAL_BENCH
    if (test.mode != last_test_mode) // 切模式清掉数值微分的历史
    {
        last_test_mode = test.mode;
        ref_prev_valid = 0;
        ref_prev_omega_valid = 0;
    }
    if (test.mode == TEST_RAMP || test.mode == TEST_INERTIA)
    {
        yaw_target_angle = angle;
        yaw_speed_ref = 0;
        torque = test.value; // 辨识直接给力矩（不经新控制器），N·m
    }
    else
#endif
    {
#if GIMBAL_BENCH
        if (test.mode == TEST_SPEED) // 速度波形：目标角速度直通，角度误差为 0
        {
            yaw_target_angle = angle;
            yaw_speed_ref = fminf(max_speed, fmaxf(-max_speed, test.value));
            theta_ref = angle;
            omega_ref = yaw_speed_ref;
        }
        else
#endif
        {
#if GIMBAL_BENCH
            if (test.mode == TEST_ANGLE) // 角度波形：目标角度直通
            {
                yaw_target_angle = test.value;
                theta_ref = yaw_target_angle;
                /* 角度目标的数值微分当参考角速度（2 ms 一拍） */
                omega_ref = ref_prev_valid ? (theta_ref - ref_prev_theta) / 0.002f : 0.0f;
                /* 再差分一次 = 参考角加速度，给 LQR 的惯量前馈 J·alpha_ref 用 */
                alpha_ref = ref_prev_omega_valid ? (omega_ref - ref_prev_omega) / 0.002f : 0.0f;
                ref_prev_theta = theta_ref;
                ref_prev_omega = omega_ref;
                ref_prev_valid = 1;
                ref_prev_omega_valid = 1;
            }
            else
#endif
            {
                yaw_target_angle += rate * 0.002f; // 遥控：目标角按指令角速度积分
                theta_ref = yaw_target_angle;
                omega_ref = rate; // 参考角速度 = 指令角速度，rad/s
            }
        }

        /* 把 volatile 参数拷进三个模块的配置 */
        yaw_ctrl_cfg.lqr.J = yaw_J;
        yaw_ctrl_cfg.lqr.B = yaw_B;
        yaw_ctrl_cfg.lqr.tau_c = yaw_tau_c;
        yaw_ctrl_cfg.lqr.omega_s = yaw_omega_s;
        yaw_ctrl_cfg.lqr.k_theta = yaw_k_theta;
        yaw_ctrl_cfg.lqr.k_omega = yaw_k_omega;
        yaw_ctrl_cfg.lqr.k_i = yaw_k_i;
        yaw_ctrl_cfg.lqr.i_limit = yaw_i_limit;
        yaw_ctrl_cfg.lqr.theta_deadband = yaw_theta_deadband;
        yaw_ctrl_cfg.eso.w0 = yaw_eso_w0;
        yaw_ctrl_cfg.eso.J = yaw_J;
        yaw_ctrl_cfg.eso.B = 0.0f; // ESO 模型不带 B：β 按无阻尼配，塞 B/J=220 会出 1.8 s 慢极点；B 归 LQR 前馈
        yaw_ctrl_cfg.bias.ki = yaw_bias_ki;
        yaw_ctrl_cfg.bias.limit = yaw_bias_limit;
        yaw_ctrl_cfg.bias.tau_meas_alpha = yaw_bias_alpha;
        yaw_ctrl_cfg.k_eso = yaw_eso_gain;
        yaw_ctrl_cfg.tau_eso_limit = yaw_eso_limit;
        yaw_ctrl_cfg.tau_max = max_torque;

        YawCtrlOut_t ctrl_out; // 本拍全部中间量
        torque = YawCtrl_Calc(&yaw_ctrl_state, &yaw_ctrl_cfg,
                              angle, speed, theta_ref, omega_ref, alpha_ref,
                              tau_meas, 0.002f, &ctrl_out);
        yaw_speed_ref = omega_ref; // EP 里看“参考角速度”

        /* 调试镜像（EP 读这些）：只台架固件编入 */
#if GIMBAL_BENCH
        yaw_dbg_e_theta = ctrl_out.lqr.e_theta;
        yaw_dbg_e_omega = ctrl_out.lqr.e_omega;
        yaw_dbg_ff_alpha = ctrl_out.lqr.tau_ff_alpha;
        yaw_dbg_ff_visc = ctrl_out.lqr.tau_ff_visc;
        yaw_dbg_ff_coul = ctrl_out.lqr.tau_ff_coul;
        yaw_dbg_tau_ff = ctrl_out.lqr.tau_ff;
        yaw_dbg_tau_p = ctrl_out.lqr.tau_p;
        yaw_dbg_tau_d = ctrl_out.lqr.tau_d;
        yaw_dbg_tau_i = ctrl_out.lqr.tau_i;
        yaw_dbg_tau_lqr = ctrl_out.lqr.tau;
        yaw_dbg_z1 = ctrl_out.z1;
        yaw_dbg_z2 = ctrl_out.z2;
        yaw_dbg_z3 = ctrl_out.z3;
        yaw_dbg_tau_eso = ctrl_out.tau_eso;
        yaw_dbg_tau_bias = ctrl_out.tau_bias;
        yaw_dbg_tau_cmd = ctrl_out.tau_cmd;
        yaw_angle_err = theta_ref - angle; // 目标 − 实际（沿用旧约定），rad
        yaw_speed_err = omega_ref - speed; // 速度目标 − 实际，rad/s
        yaw_pid_torque = ctrl_out.lqr.tau_p + ctrl_out.lqr.tau_d + ctrl_out.lqr.tau_i; // PID 部分，N·m
        yaw_debug_ff = ctrl_out.lqr.tau_ff; // 前馈合计，N·m
#endif
    }

    if (!isfinite(torque))
    {
        YawReset(angle);
        return;
    }
    yaw_torque = sign * fminf(max_torque, fmaxf(-max_torque, torque));
    DMMotorSetRef(yaw_motor, yaw_torque);
    DMMotorEnable(yaw_motor);
}
