#include "robot_def.h"
#include "gimbal_yaw.h"
#include "dm4310_config.h"
#include "chassis_command.h"
#include <math.h>
#if GIMBAL_BENCH
#include "yaw_test.h"
#include "yaw_home.h"
#include "mouse_yaw_rx.h"
#include "vision_target_rx.h"
#endif
#include "gimbal_imu_rx.h"
#include "yaw_compensation.h"
#include "yaw_ctrl.h"

// 对正车头时的输出轴绝对位置，rad。滑环允许连续旋转。
YAW_PARAM float yaw_zero_angle = 1.72408f; // 2026-12-25 重新实测：云台朝前时 yaw 电机原始 position=1.72408 rad
YAW_PARAM int8_t yaw_sign = 1;
// 2026-12-23 上位机双前馈 60 s 达标 95.59%。台架角度 Kp 9→37，速度 Kp/Ki 0.74/0.18→0.98/0。
YAW_PARAM float yaw_angle_kp = GIMBAL_BENCH ? 37.f : 9.f;

YAW_PARAM float yaw_angle_ki = 0;
YAW_PARAM float yaw_angle_kd = 0;
YAW_PARAM float yaw_speed_kp = GIMBAL_BENCH ? .98f : .74f;
YAW_PARAM float yaw_speed_ki = GIMBAL_BENCH ? 0.f : .18f;
YAW_PARAM float yaw_speed_kd = 0.0005f;

YAW_PARAM float yaw_speed_max = 8.f;

YAW_PARAM float yaw_torque_max = 3.f; // 台架 7→3 N·m，与本次验收及正式版一致
volatile float yaw_target_angle;
volatile float yaw_target_angle_deg; // 度数镜像，仅供 EP 显示/准度核对
volatile float yaw_speed_ref;
volatile float yaw_torque;
volatile DM_Motor_Measure_s yaw_motor_feedback;

/* ===== ESO-LQR 控制律（yaw_ctrl：LQR + ESO + bias），与新架构控制律并存 ===== */
volatile uint8_t yaw_ctrl_use_eso_lqr = 0; // 0=新架构(角度PID+速度PID+前馈+LESO)，1=ESO-LQR；EP 可在线切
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

static YawCtrlState_t yaw_ctrl_state;    // 三个模块的运行状态
static YawCtrlConfig_t yaw_ctrl_cfg;     // 三个模块的配置（每拍从上面 volatile 拷）
static float eso_ref_prev_theta;         // 上一拍参考角（数值微分求参考角速度），rad
static float eso_ref_prev_omega;         // 上一拍参考角速度（再差分求参考角加速度），rad/s
static uint8_t eso_ref_prev_valid;       // 0=还没上一拍

/* ESO-LQR 一个控制周期：参考角速度/角加速度由目标角数值微分得到（2 ms 一拍）。
 * speed_ref_direct=1 时直接用 yaw_speed_ref 作参考角速度（台架 TEST_SPEED 模式）。 */
static float YawEsoLqrStep(float theta, float omega, float tau_meas, uint8_t speed_ref_direct)
{
    float theta_ref = yaw_target_angle;
    float omega_ref = 0.0f;
    float alpha_ref = 0.0f;

    if (speed_ref_direct)
    {
        theta_ref = theta;
        omega_ref = yaw_speed_ref;
        eso_ref_prev_valid = 0;
    }
    else if (eso_ref_prev_valid)
    {
        omega_ref = (theta_ref - eso_ref_prev_theta) / 0.002f;
        alpha_ref = (omega_ref - eso_ref_prev_omega) / 0.002f;
    }
    if (!speed_ref_direct)
    {
        /* 目标角被直接改写（视觉/回正/测试）时会产生跳变，参考速度限幅取 yaw_speed_max */
        const float lim = fmaxf(yaw_speed_max, 20.94f);
        omega_ref = fmaxf(-lim, fminf(lim, omega_ref));
        alpha_ref = fmaxf(-lim / 0.002f, fminf(lim / 0.002f, alpha_ref));
        eso_ref_prev_theta = theta_ref;
        eso_ref_prev_omega = omega_ref;
        eso_ref_prev_valid = 1u;
    }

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
    yaw_ctrl_cfg.eso.B = yaw_B; // B 也接进 ESO 模型（β 已按带阻尼配）→ z3 只剩电机以外的力
    yaw_ctrl_cfg.bias.ki = yaw_bias_ki;
    yaw_ctrl_cfg.bias.limit = yaw_bias_limit;
    yaw_ctrl_cfg.bias.tau_meas_alpha = yaw_bias_alpha;
    yaw_ctrl_cfg.k_eso = yaw_eso_gain;
    yaw_ctrl_cfg.tau_eso_limit = yaw_eso_limit;
    yaw_ctrl_cfg.tau_max = yaw_torque_max;

    YawCtrlOut_t ctrl_out;
    const float torque = YawCtrl_Calc(&yaw_ctrl_state, &yaw_ctrl_cfg, theta, omega,
                                      theta_ref, omega_ref, alpha_ref,
                                      tau_meas, 0.002f, &ctrl_out);
    yaw_speed_ref = omega_ref;
#if GIMBAL_BENCH
    yaw_angle_err = theta_ref - theta; // 沿用旧约定：目标 − 实际，rad
    yaw_angle_err_deg = yaw_angle_err * 57.29577951f;
    yaw_speed_err = omega_ref - omega;
    yaw_pid_torque = ctrl_out.lqr.tau_p + ctrl_out.lqr.tau_d + ctrl_out.lqr.tau_i;
#endif
    yaw_debug_ff = ctrl_out.lqr.tau_ff; // 前馈合计（EP 可观）
    return torque;
}

static DMMotorInstance *yaw_motor;
static PIDInstance angle_pid, speed_pid;
static uint8_t active;
#if GIMBAL_BENCH
static uint8_t last_mouse_remote; // 鼠标台架切入首拍锚定当前反馈角
#endif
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
    DMMotorSetAutoEnableRetry(yaw_motor, 1); // 上电电机比 MCU 晚就绪错过单次 0xFC 时，使能请求期间自动补发直至硬件使能
    DMMotorStop(yaw_motor);
    DMMotorSetCtrlMode(yaw_motor, DM_CTRL_TORQUE);
    PID_Init_Config_s pid = {.Improve = PID_Integral_Limit | PID_Trapezoid_Intergral |
                                         PID_Derivative_On_Measurement,
                             .MaxOut = yaw_speed_max, .IntegralLimit = yaw_speed_max};
    PIDInit(&angle_pid, &pid);
    pid.MaxOut = pid.IntegralLimit = yaw_torque_max;
    PIDInit(&speed_pid, &pid);
    YawCtrl_Init(&yaw_ctrl_state, 0.0f, 0.0f); // ESO-LQR 初始化（首帧反馈来了会再同步一次）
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
    YawCtrl_Reset(&yaw_ctrl_state, isfinite(angle) ? angle : 0.0f, 0.0f); // ESO-LQR 复位
    eso_ref_prev_valid = 0;                                                // 参考微分历史清掉
#if GIMBAL_BENCH
    yaw_pid_torque = yaw_angle_err = yaw_angle_err_deg = yaw_speed_err = 0;
    last_mouse_remote = 0;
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
    // 0x317 是所有源的拨杆许可，0x31B 手动输入不能绕过停止或跨板超时。
    const float feedback = yaw_imu_angle; // 修正后 INS 输出已是机头零点，闭环直接用 IMU 航向（与正式一致），不再叠 feedback_offset_deg
    const float feedback_rate = yaw_imu_speed_filtered;
    yaw_feedback_angle_deg = feedback * 57.29577951f;
    yaw_feedback_speed_deg = feedback_rate * 57.29577951f;
    const uint8_t cmd_ok = VisionBenchEnabled();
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
#if !GIMBAL_BENCH
    uint8_t mouse_on = 0;
    float mouse_step = 0.f;
#endif
    uint8_t permitted = located && cmd_ok &&
        isfinite(yaw_speed_max) && yaw_speed_max > 0 &&
        isfinite(yaw_torque_max) && yaw_torque_max > 0;
#if GIMBAL_BENCH
    yaw_actual_torque = sign * sample.torque;
    yaw_actual_speed = speed;
    yaw_actual_speed_deg = speed * 57.29577951f;
    VisionYawCommand vision;
    float home_target = 0.f;
    const uint8_t home_key = ChassisYawHomeKeyEdge();
    if (!cmd_ok) YawHomeStop();
    const YawHomeCtrl_e home_ctrl = !cmd_ok ? YAW_HOME_CTRL_HOLD_OFF : YawHomeStep(
        located && gimbal_imu_online && isfinite(feedback) && isfinite(feedback_rate),
        feedback, yaw_relative_angle, feedback_rate, cmd_ok,
        home_key, &home_target);
    const uint8_t home_drive = home_ctrl == YAW_HOME_CTRL_DRIVE;
    const uint8_t home_hold = home_ctrl == YAW_HOME_CTRL_HOLD_OFF;
    // 回正/偏置装载期间 run=0 调用 YawTestUpdate，清鼠标余量池并避免鼠标/波形/自瞄源抢目标。
    AxisTestInput test = YawTestUpdate(home_ctrl == YAW_HOME_CTRL_NORMAL ? permitted : 0,
                                       angle, speed, feedback, &vision);
    const uint8_t speed_source = 1;
    if (home_ctrl != YAW_HOME_CTRL_NORMAL)
    {
        test.mode = TEST_ANGLE; // DRIVE 期复用原角度环（target 由回正模块按限速推进），HOLD_OFF 期直接撤力
        test.value = home_target;
        vision = (VisionYawCommand){0};
    }
    const uint8_t rate_ready = (test.mode == TEST_ANGLE || test.mode == TEST_REMOTE) && gimbal_imu_online;
    if (!rate_ready)
        YawRateFFReset();
    permitted = permitted && !home_hold && (home_drive || test.mode != TEST_IDLE) && gimbal_imu_online;
#else
    const uint8_t speed_source = 1;
    permitted = permitted && gimbal_imu_online && isfinite(feedback) &&
                isfinite(feedback_rate) && isfinite(rate);
#if WHEELLEG_REMOTE_MODE == WHEELLEG_REMOTE_DBUS
    // 余量池在早退前步进一次（permitted=0 时清余账），鼠标激活用余量步长替代 rate*0.002。
    mouse_step = ChassisYawMouseStep(0.002f, permitted, &mouse_on);
#endif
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
    if (test.mode != TEST_REMOTE)
        last_mouse_remote = 0;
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
        const uint8_t speed_open = test.mode == TEST_SPEED; // 台架速度波形：目标角速度直通，不过角度环
        if (speed_open)
        {
            yaw_target_angle = feedback;
            yaw_speed_ref = fminf(max_speed, fmaxf(-max_speed, test.value));
        }
        else
#endif
        {
#if GIMBAL_BENCH
            if (test.mode == TEST_REMOTE)
            {
                if (!last_mouse_remote)
                    yaw_target_angle = feedback;
                yaw_target_angle += test.value; // 余量池本拍角度增量，后续原角度环+YawRateFF 不变
                last_mouse_remote = 1;
            }
            else if (test.mode == TEST_ANGLE)
                yaw_target_angle = test.value;
            else
#endif
#if GIMBAL_BENCH
                yaw_target_angle += rate * 0.002f;
#elif WHEELLEG_REMOTE_MODE == WHEELLEG_REMOTE_DBUS
                // 鼠标模式积分余量池角度增量（切入首拍增量 0，保留 home_pending 回机头目标）；摇杆仍积分 rate。
                yaw_target_angle += mouse_on ? mouse_step : rate * 0.002f;
#else
                yaw_target_angle += rate * 0.002f;
#endif
        }
        if (yaw_ctrl_use_eso_lqr) // ===== ESO-LQR 控制律（原 yaw_ctrl），替代下面的角度/速度 PID + 前馈 + LESO =====
        {
#if GIMBAL_BENCH
            torque = YawEsoLqrStep(feedback, feedback_rate, sign * sample.torque, speed_open);
#else
            torque = YawEsoLqrStep(feedback, feedback_rate, sign * sample.torque, 0u);
#endif
        }
        else
        {
#if GIMBAL_BENCH
            if (!speed_open)
#endif
            {
                yaw_speed_ref = PIDCalculate(&angle_pid, feedback, yaw_target_angle);
#if GIMBAL_BENCH
                if (rate_ready)
#endif
                {
#if GIMBAL_BENCH
                    // 更新本地差分历史，外部速度可用时只替换输出，避免恢复时产生尖峰。
                    float ff = YawRateFFUpdate(yaw_target_angle, 3u);
                    const float gain = yaw_vision_vel_gain, limit = yaw_rate_ff_max;
                    if (vision.ff_valid && yaw_vision_vel_ff_enable == 1 &&
                        yaw_rate_ff_enable == 1 && isfinite(vision.vel) &&
                        isfinite(gain) && gain >= 0 && isfinite(limit) && limit > 0)
                    {
                        ff = fmaxf(-limit, fminf(limit, gain * vision.vel));
                        yaw_rate_ff_output = ff;
                    }
                    yaw_speed_ref += ff;
#else
                    yaw_speed_ref += YawRateFFUpdate(yaw_target_angle, 3u);
#endif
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
#if GIMBAL_BENCH
            yaw_debug_ff = YawVisionComp(angle, speed, yaw_speed_ref,
                                         vision.ff_valid ? vision.acc : NAN);
#else
            yaw_debug_ff = YawComp(angle, speed, yaw_speed_ref);
#endif
            yaw_debug_ff += YawAngleFeedforward(yaw_imu_angle_deg * 0.01745329252f,
                                                 yaw_speed_ref, gimbal_imu_online);
            torque += yaw_debug_ff;
            torque += YawLesoUpdate(feedback_rate, speed_source, gimbal_imu_online);
        }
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
    // 饱和时各项贡献不可分，丢弃本次预测，下一拍重新对齐；ESO-LQR 模式下新架构 LESO 不参与。
    if (yaw_ctrl_use_eso_lqr || applied != torque)
        YawLesoReset();
    else
        YawLesoRecord(applied, yaw_debug_ff);
    yaw_torque = sign * applied;
    yaw_target_angle_deg = yaw_target_angle * 57.29577951f;
    DMMotorSetRef(yaw_motor, yaw_torque);
    DMMotorEnable(yaw_motor);
}
