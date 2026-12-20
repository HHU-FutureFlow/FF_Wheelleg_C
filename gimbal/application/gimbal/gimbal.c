#include "gimbal.h"
#include "robot_def.h"
#include "dmmotor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "bsp_log.h"
#include <math.h>

extern void Can1SniffSweep(void); // 临时调试：CAN1 候选 ID 扫描（bsp_can.c）

/* 云台 yaw/pitch 两个 DM4310 电机实例。CAN1 同时承载板间指令 0x311/0x312。 */
static DMMotorInstance *yaw_motor;   // yaw（偏航）电机实例
static DMMotorInstance *pitch_motor; // pitch（俯仰）电机实例

/* 通信测试阶段的 ID。pitch 按用户设置 CAN ID=7、MASTER ID=7；
 * yaw 还不能与 pitch 相同（会抢总线），先占位 8，等实际 ID 确认后修改。 */
#define GIMBAL_YAW_CAN_ID 6   // yaw 电机 CAN ID（试 6，前两个 7/8 都无回应）
#define GIMBAL_PITCH_CAN_ID 7 // pitch 电机 CAN ID

// Standalone debug symbols for VarScope：指针内的反馈量不能直接在线读取，这里做镜像。
volatile float gimbal_debug_yaw_position;     // yaw 反馈位置，rad
volatile float gimbal_debug_yaw_velocity;     // yaw 反馈速度，rad/s
volatile float gimbal_debug_pitch_position;     // pitch 归一化角度，水平为 0、上仰为正，rad
volatile float gimbal_debug_pitch_velocity;     // pitch 归一化角速度，rad/s
volatile float gimbal_debug_pitch_raw_position; // pitch 电机原始角度，rad，用于重新标定水平零点
volatile float gimbal_debug_pitch_raw_velocity; // pitch 电机原始角速度，rad/s
volatile uint8_t gimbal_debug_yaw_online;       // yaw 收到过至少一帧反馈为 1
volatile uint8_t gimbal_debug_pitch_online;     // pitch 收到过至少一帧反馈为 1
volatile uint32_t gimbal_debug_loop_cnt;        // 心跳计数器：每跑一次 GimbalControlTask 加 1（500 Hz）
volatile uint8_t gimbal_debug_stage;            // 当前阶段：0=空闲/非斜坡测 1=等 8s 2=正斜坡 3=正暂停 4=负斜坡 5=负暂停 6=做完

/* pitch 串级 PID 在线整定参数（EP/VarScope 可直接改） */
volatile float pitch_target_angle = 0.0f;      // pitch 目标角度，rad（水平为 0，上仰为正）
volatile float pitch_zero_angle = -2.7281227f; // 现场水平时读到的原始角度，作为水平 0° 基准，rad
volatile int8_t pitch_sign = 1;               // 角度/力矩统一方向（2026-12-19 零力矩标定：旧的 pitch_sign=-1 下俯为正，反了；+1 后上仰为正）
volatile float pitch_angle_kp = 4.0f;          // 角度环 Kp
volatile float pitch_angle_ki = 0.0f;          // 角度环 Ki
volatile float pitch_angle_kd = 0.0f;          // 角度环 Kd
volatile float pitch_speed_kp = 1.2f;          // 速度环 Kp（0.85→1.2，净阻尼就是 Kp，提到 1.2 压 8/16 Hz 纹波）
volatile float pitch_speed_ki = 0.0f;          // 速度环 Ki（1.0→0：稳态由 FF 负责，Ki 只剩 WAIT 期积分+0.054 抬高起步超调）
volatile float pitch_speed_kd = 0.0f;          // 速度环 Kd
volatile float pitch_angle_max_speed = 2.0f;   // 外环输出限幅，rad/s
volatile float pitch_torque_max = 2.0f;        // 内环输出/力矩限幅，N·m（1.0→2.0，让斜坡能推过静摩擦）
volatile uint8_t pitch_pid_enable = 0;         // 1=使能 pitch 控制，0=零力矩（临时：验证 yaw 上传时先关掉）

/* 临时阶跃测试：在 +0.15 rad 和 -0.15 rad 之间循环，PID 参数不改。 */
volatile uint8_t pitch_step_test = 0;          // 1=自动循环 ±0.15 rad，0=不使用阶跃
#define PITCH_STEP_AMPLITUDE 0.15f             // 阶跃幅值，rad（0.3→0.15：−0.3 超机械行程）
#define PITCH_STEP_HOLD_MS 3000u               // 每个目标保持时间，ms

/* 正弦跟随测试：目标角度 = amp·sin(2π·f·t)，看外环追随效果。 */
volatile uint8_t pitch_sine_test = 0;          // 1=正弦跟随测试，0=不使用
volatile float pitch_sine_amp = 0.15f;         // 正弦幅值，rad
volatile float pitch_sine_hz = 0.5f;           // 正弦频率，Hz

/* 速度内环直通测试：只追低速挡，追上并稳定 1 s 自动刹车，或撞到预警线被刹车。
 * 内环调好后再把 pitch_speed_test 置 0，回到角度-速度串级。 */
volatile uint8_t pitch_speed_test = 0;         // 1=速度内环直通测试，0=正常串级串级
volatile float pitch_speed_test_gear = 0.6f;   // 测试速度目标，rad/s（Ki=0 验证：0.2 → 0.4 → 0.6）
volatile uint8_t pitch_speed_test_result;      // 0=进行中 1=追上并稳定 2=撞预警线
#define PITCH_SPEED_TEST_TOL 0.05f             // 判定“追上”的速度误差阈值，rad/s
#define PITCH_SPEED_TEST_STABLE_MS 1000u       // 连续稳定时间，ms
#define PITCH_SPEED_TEST_START_DELAY_MS 8000u  // 开始前空窗期，ms（留时间点采样）

#define PITCH_VEL_FILTER_TAU_S 0.002f          // 速度反馈低通时间常数，s（0.005→0.002：18 Hz 上相位落后 30°→13°）
static float pitch_vel_f;                      // 滤波后的速度反馈，rad/s，上正
volatile float pitch_debug_velocity_f;         // 调试用：滤波后速度反馈，rad/s

/* 47 Hz 陷波：Kp 提到 1.2 后三档都在 46~49 Hz 起振（轴系共振被延迟放大）。
 * 只压这一条；对 8/16/23.5 Hz 纹波几乎不动（|H|≥0.99，相位 ≤9°）。 */
volatile uint8_t pitch_notch_enable = 1;       // 1=速度反馈过陷波，0=旁路
volatile float pitch_notch_f0_hz = 47.0f;      // 陷波中心频率，Hz
volatile float pitch_notch_q = 4.0f;           // 陷波 Q，越大越窄
static float pitch_notch_b0, pitch_notch_b1, pitch_notch_b2; // 分子系数（a0 已归一）
static float pitch_notch_a1, pitch_notch_a2;                 // 分母系数（a0 已归一）
static float pitch_notch_x1, pitch_notch_x2;                 // 输入历史
static float pitch_notch_y1, pitch_notch_y2;                 // 输出历史
volatile float pitch_debug_velocity_pid;      // 调试用：送进 PID 的速度（过陷波后），rad/s

static float PitchNotch(float x)              // 二阶陷波（RBJ，fs=500 Hz）
{
    if (!pitch_notch_enable)
    {
        pitch_notch_x1 = pitch_notch_x2 = x;
        pitch_notch_y1 = pitch_notch_y2 = x;
        return x;
    }
    const float y = pitch_notch_b0 * x + pitch_notch_b1 * pitch_notch_x1 + pitch_notch_b2 * pitch_notch_x2
                    - pitch_notch_a1 * pitch_notch_y1 - pitch_notch_a2 * pitch_notch_y2;
    pitch_notch_x2 = pitch_notch_x1;
    pitch_notch_x1 = x;
    pitch_notch_y2 = pitch_notch_y1;
    pitch_notch_y1 = y;
    return y;
}

typedef enum
{
    PITCH_SPEED_TEST_IDLE = 0,
    PITCH_SPEED_TEST_WAIT,
    PITCH_SPEED_TEST_RUN,
    PITCH_SPEED_TEST_BRAKE,
    PITCH_SPEED_TEST_DONE,
} PitchSpeedTestState_e;
volatile uint8_t pitch_speed_test_state;       // 0=空闲 1=等待 2=追速度 3=刹车 4=结束

/* 力矩斜坡测量：自动做 5 组，每组缓慢向上加到刚动、再向下加到刚动。 */
volatile uint8_t pitch_ramp_test = 0;          // 1=运行力矩斜坡测量，0=关闭
volatile float pitch_ramp_up_last;             // 最近一次向上脱离力矩，N·m
volatile float pitch_ramp_down_last;           // 最近一次向下脱离力矩，N·m
volatile float pitch_ramp_up_avg;              // 向上脱离力矩平均值，N·m
volatile float pitch_ramp_down_avg;            // 向下脱离力矩平均值，N·m
volatile float pitch_ramp_gravity;             // 估计重力矩，N·m
volatile float pitch_ramp_friction;            // 估计静摩擦力矩，N·m
volatile uint8_t pitch_ramp_group;             // 当前组号 1..5
volatile uint8_t pitch_ramp_done;              // 5 组完成=1
volatile uint8_t pitch_ramp_up_fail_last;      // 最近一次向上测到力矩上限仍未动=1（不计入平均）
volatile uint8_t pitch_ramp_down_fail_last;    // 最近一次向下测到力矩上限仍未动=1（不计入平均）
#define PITCH_RAMP_GROUPS 3u                   // 5→3 组，缩短测试时长（单组~7 s）
#define PITCH_RAMP_START_DELAY_MS 8000u        // 开始测量前等待时间，ms（留时间点开始采样）
#define PITCH_RAMP_RATE 0.2f                   // 斜坡力矩速率，N·m/s（0.1→0.2，加快到总时~22s）
#define PITCH_RAMP_MOVE_THRESHOLD 0.05f        // 判定开始转动的角度变化，rad（0.02→0.05）
#define PITCH_RAMP_CONFIRM_TICKS 10u           // 角度变化需连续满足的控制周期数（2ms×10=20ms）
#define PITCH_RAMP_SETTLE_MS 600u              // 换向前等待停稳时间，ms

/* 转动惯量测量：等 8s 后向上施加恒定力矩，测角加速度 α，J=(T−重力−摩擦)/α。 */
volatile uint8_t pitch_inertia_test = 0;        // 1=运行转动惯量测量，0=关闭
volatile float pitch_inertia_torque = 0.7f;     // 恒定测试力矩，N·m（向上，1.0→0.7 验证线性）
volatile uint8_t pitch_inertia_hold = 0;        // 1=到达 v1 后继续出力（手动断电），0=自动卸力
volatile float pitch_inertia_v0 = 0.1f;         // 开始计时的速度，rad/s（0.2→0.1）
volatile float pitch_inertia_v1 = 1.5f;         // 结束计时的速度，rad/s（0.8→1.5，拉长计时区间减量化误差）
volatile float pitch_inertia_gravity = 0.165f;  // 已知重力矩，N·m（斜坡实测）
volatile float pitch_inertia_friction = 0.105f; // 动摩擦，N·m（由 1.0/0.7 N·m 两组反解，不是静摩擦 0.293）
volatile float pitch_inertia_alpha;             // 测得的角加速度，rad/s²
volatile float pitch_inertia_j;                 // 最近一次测得的转动惯量，kg·m²
volatile float pitch_inertia_j_avg;             // 5 组平均转动惯量，kg·m²
volatile uint8_t pitch_inertia_group;           // 当前组号 1..5
volatile uint8_t pitch_inertia_done;            // 测完=1
#define PITCH_INERTIA_GROUPS 5u                // 自动测量组数
#define PITCH_INERTIA_START_DELAY_MS 8000u     // 开始前等待时间，ms（留时间点采样）
#define PITCH_INERTIA_SETTLE_MS 800u          // 每组后零力矩等待时间，ms
#define PITCH_INERTIA_TIMEOUT_MS 3000u         // 最大施加力矩时间，ms
#define PITCH_INERTIA_MAX_TRAVEL 0.35f         // 允许移动的最大角度，rad
#define PITCH_INERTIA_MAX_SPEED 3.0f           // 允许最大速度，rad/s

typedef enum
{
    PITCH_INERTIA_IDLE = 0,
    PITCH_INERTIA_WAIT,
    PITCH_INERTIA_PUSH,
    PITCH_INERTIA_SETTLE,
    PITCH_INERTIA_DONE,
} PitchInertiaState_e;
static PitchInertiaState_e pitch_inertia_state; // 惯量测量状态机
static uint32_t pitch_inertia_start_ms;         // 进入等待的时间，ms
static uint32_t pitch_inertia_push_ms;          // 开始施加力矩的时间，ms
static uint32_t pitch_inertia_t0_ms;            // 速度到达 v0 的时间，ms
static uint32_t pitch_inertia_t1_ms;            // 速度到达 v1 的时间，ms
static uint32_t pitch_inertia_settle_ms;        // 每组结束零力矩等待开始时间，ms
static float pitch_inertia_start_angle;         // 施加力矩时的起始角度，rad
static uint8_t pitch_inertia_t0_valid;          // 已记录 t0 标志
static uint8_t pitch_inertia_done_cnt;          // 已完成的组数
static float pitch_inertia_j_sum;               // 转动惯量累计和
static uint8_t pitch_inertia_j_cnt;             // 有效测量组数
static uint8_t pitch_inertia_measured;          // 本组已记录 α/J（hold 时避免重复）

/* 前馈补偿：重力矩 + 摩擦 + 惯量，系数来自斜坡/惯量实测。 */
volatile uint8_t pitch_ff_enable = 1;          // 1=开启前馈，0=关闭（用于对比）
volatile uint8_t pitch_ff_accel_enable = 1;    // 1=开启加速度（惯量）前馈
volatile float pitch_ff_g_sin = -0.12f;        // 重力前馈 sin 系数，N·m（双方向拟合 2026-12-19：上仰/下俯 0.2 rad/s）
volatile float pitch_ff_g_cos = 0.109f;        // 重力前馈 cos 系数，N·m（2026-12-19 斜坡标定：angle≈0 处重力 0.1088）
volatile float pitch_ff_gravity_max = 0.19f;   // 重力前馈幅值，N·m（刹车距离估算用最坏情况）
volatile float pitch_ff_friction = 0.28f;      // 摩擦前馈常数，N·m（刹车距离估算与兜底用；2026-12-19 匀速实测 0.2 rad/s 处 0.28）
volatile float pitch_ff_friction_hi = 0.285f;  // 摩擦前馈曲线：零速拦截，N·m（实测 0.2→0.294，0.4→0.302，0.6→0.312，几乎平）
volatile float pitch_ff_friction_b = 0.045f;   // 摩擦前馈曲线：斜率，N·m/(rad/s)（0.4 速度区间只涨 0.018）
volatile float pitch_ff_friction_lo = 0.285f;  // 摩擦前馈曲线：下限，N·m
volatile float pitch_ff_kick_torque = 0.03f;   // 起步补的静摩擦差 = 静摩擦 0.31 − 动摩擦 0.28，N·m（没动时给，动起来衰减）
volatile float pitch_ff_kick_decay_tau_s = 0.05f; // 动起来后静摩擦差回落的时间常数，s（硬切会在切换点抖一下）
#define PITCH_FF_KICK_DONE_V 0.03f             // 认为“已经起来了”的速度阈值，rad/s（静止噪声只有 0.0073）
#define PITCH_FF_KICK_TIMEOUT_MS 500u          // 起步突跳最长时间，ms，防卡死
static uint8_t pitch_ff_kick_active;           // 1=正在起步突跳（还没动）
static float pitch_ff_kick;                    // 突跳力矩，N·m，带符号（上正）
static float pitch_ff_ref_prev;                // 上一拍的速度目标，rad/s（用来判断“起步”和“反向”）
static uint32_t pitch_ff_kick_t0_ms;           // 本次突跳开始时刻，ms
volatile float pitch_ff_inertia = 0.0118f;     // 转动惯量，kg·m²（实测 5 组均值 0.0118）
volatile float pitch_debug_ff;                 // 当前前馈总力矩，N·m
#define PITCH_FF_SPEED_DEADBAND 0.05f          // 速度死区：小于此值不加摩擦前馈，rad/s
#define PITCH_FF_ALPHA_TAU_S 0.03f             // 速度目标低通时间常数，s
#define PITCH_FF_ALPHA_MAX 100.0f              // 参考角加速度限幅，rad/s²
static float pitch_ff_speed_f;                 // 滤波后的速度目标，rad/s
static float pitch_ff_speed_prev;              // 上一拍滤波后的速度目标，rad/s

/* 限位预警/刹车：停止距离 s_stop = v²/(2a) + |v|·T_delay，a=(T_brake−重力−摩擦)/J。
 * 预警线 x_warn = x_limit ∓ (v_max²/(2a) + v_max·T_delay + margin)。 */
volatile float pitch_limit_max = 0.582f;    // 机械上限位实测值，rad（2026-12-19 零力矩标定：上仰停点）
volatile float pitch_limit_min = -0.601f;   // 机械下限位实测值，rad（2026-12-19 零力矩标定：下俯停点）
volatile float pitch_limit_margin = 0.02f;  // 预警额外余量，rad
volatile float pitch_limit_delay_s = 0.02f; // 刹车生效延迟，s
volatile float pitch_brake_torque = 0.8f;   // 刹车时反向力矩，N·m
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

static PIDInstance pitch_angle_pid; // pitch 角度外环
static PIDInstance pitch_speed_pid; // pitch 速度内环

static uint8_t pitch_step_started;      // 角度阶跃计时是否已启动
static uint32_t pitch_step_last_ms;     // 上次切换角度目标的时间，ms
static int8_t pitch_step_sign = 1;      // 当前角度阶跃方向：+1=+0.3 rad，-1=-0.3 rad
static uint8_t pitch_sine_started;      // 正弦测试计时是否已启动
static uint32_t pitch_sine_t0_ms;       // 正弦测试起始时刻，ms
static uint32_t pitch_speed_test_ok_ms; // 速度误差连续合格的开始时间，ms
static uint32_t pitch_speed_test_start_ms; // 进入速度测试的时间，ms

typedef enum
{
    PITCH_RAMP_IDLE = 0,
    PITCH_RAMP_WAIT,
    PITCH_RAMP_UP,
    PITCH_RAMP_UP_PAUSE,
    PITCH_RAMP_DOWN,
    PITCH_RAMP_DOWN_PAUSE,
    PITCH_RAMP_DONE,
} PitchRampState_e;
static PitchRampState_e pitch_ramp_state;       // 斜坡测试状态机
static float pitch_ramp_torque;                 // 当前斜坡力矩，N·m，归一化上正
static float pitch_ramp_start_angle;            // 当前斜坡起始角度，rad
static float pitch_ramp_up_sum;                 // 向上脱离力矩累计和
static float pitch_ramp_down_sum;               // 向下脱离力矩累计和
static uint8_t pitch_ramp_completed_groups;     // 已完成组数
static uint32_t pitch_ramp_pause_ms;            // 暂停开始时间，ms
static uint32_t pitch_ramp_start_ms;            // 上电进入斜坡测试的时间，ms
static uint8_t pitch_ramp_up_valid_cnt;         // 向上的有效样本数（未打满上限的组）
static uint8_t pitch_ramp_down_valid_cnt;       // 向下的有效样本数
static uint8_t pitch_ramp_move_ticks;           // 角度变化连续满足阈值的控制周期数

static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息

void GimbalInit(void)
{
    Motor_Init_Config_s config = {
        .can_init_config = {
            .can_handle = &hcan1,       // 云台电机使用 CAN1
            .tx_id = GIMBAL_YAW_CAN_ID, // yaw 电机控制/反馈 CAN ID 占位
            .rx_id = GIMBAL_YAW_CAN_ID, // yaw 电机反馈 CAN ID 占位
        },
        .controller_setting_init_config = {
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 电机方向不反向，方向由 pitch_pid_dir 控制
            .angle_feedback_source = MOTOR_FEED,          // 角度反馈来自电机自身
            .speed_feedback_source = MOTOR_FEED,          // 速度反馈来自电机自身
        },
    };

    yaw_motor = DMMotorInit(&config);
    DMMotorSetCtrlMode(yaw_motor, DM_CTRL_TORQUE); // yaw 暂不用，保持零力矩

    config.can_init_config.can_handle = &hcan2;              // pitch 改接到 CAN2（2026-12-19 理线后实测）
    config.can_init_config.tx_id = GIMBAL_PITCH_CAN_ID;      // pitch 电机 CAN ID
    config.can_init_config.rx_id = GIMBAL_PITCH_CAN_ID;      // pitch 反馈 CAN ID
    pitch_motor = DMMotorInit(&config);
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

    /* 速度反馈陷波（47 Hz）系数：按 500 Hz 采样一次算好 */
    {
        const float w0 = 2.0f * 3.14159265f * pitch_notch_f0_hz / 500.0f;
        const float alpha = sinf(w0) / (2.0f * pitch_notch_q);
        const float a0 = 1.0f + alpha;
        pitch_notch_b0 = 1.0f / a0;
        pitch_notch_b1 = -2.0f * cosf(w0) / a0;
        pitch_notch_b2 = 1.0f / a0;
        pitch_notch_a1 = -2.0f * cosf(w0) / a0;
        pitch_notch_a2 = (1.0f - alpha) / a0;
    }

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    LOGINFO("[gimbal] DM4310 init done, yaw id=%d pitch id=%d",
            GIMBAL_YAW_CAN_ID, GIMBAL_PITCH_CAN_ID);
}

/* 500Hz pitch 串级 PID：角度外环 -> 速度内环 -> 力矩，直接写入 DM 电机目标。 */
void GimbalControlTask(void)
{
    if (pitch_motor == NULL)
        return;

    /* 临时调试：开机后前 5 秒，每 0.5 秒扫一次 yaw 的 CAN ID */
    {
        static uint16_t sweep_div;
        static uint8_t sweep_left = 10u;
        if (sweep_left != 0u && ++sweep_div >= 250u)
        {
            sweep_div = 0u;
            sweep_left--;
            Can1SniffSweep();
        }
    }

    const uint8_t online = pitch_motor->measure.init_flag; // pitch 是否收到反馈
    const float raw_angle = pitch_motor->measure.total_position; // pitch 原始角度，rad
    const float raw_velocity = pitch_motor->measure.velocity;    // pitch 原始速度，rad/s
    const float angle = (float)pitch_sign * (raw_angle - pitch_zero_angle); // 水平为 0、上仰为正的角度，rad
    const float velocity = (float)pitch_sign * raw_velocity;                // 同方向的速度，rad/s

    if (!pitch_pid_enable || !online)
    {
        DMMotorStop(pitch_motor);
        if (online)
            pitch_target_angle = angle; // 未使能时目标跟随当前角度，使能瞬间不产生冲击
        else
            pitch_target_angle = 0.0f; // 未收到反馈前不能把无效角度当目标
        PIDReset(&pitch_angle_pid);
        PIDReset(&pitch_speed_pid);
        pitch_step_started = 0;
        pitch_sine_started = 0;
        pitch_speed_test_state = PITCH_SPEED_TEST_IDLE;
        pitch_speed_test_result = 0;
        pitch_speed_test_ok_ms = 0;
        pitch_ramp_state = PITCH_RAMP_IDLE;
        pitch_ramp_torque = 0.0f;
        pitch_ramp_done = 0;
        pitch_ramp_group = 0;
        pitch_ramp_up_last = 0.0f;
        pitch_ramp_down_last = 0.0f;
        pitch_ramp_up_avg = 0.0f;
        pitch_ramp_down_avg = 0.0f;
        pitch_ramp_gravity = 0.0f;
        pitch_ramp_friction = 0.0f;
        pitch_ramp_up_fail_last = 0;
        pitch_ramp_down_fail_last = 0;
        pitch_ramp_up_valid_cnt = 0;
        pitch_ramp_down_valid_cnt = 0;
        pitch_ramp_move_ticks = 0;
        pitch_inertia_state = PITCH_INERTIA_IDLE;
        pitch_inertia_done = 0;
        pitch_inertia_alpha = 0.0f;
        pitch_inertia_j = 0.0f;
        pitch_inertia_j_avg = 0.0f;
        pitch_inertia_group = 0;
        pitch_inertia_t0_valid = 0;
        pitch_inertia_done_cnt = 0;
        pitch_inertia_j_sum = 0.0f;
        pitch_inertia_j_cnt = 0;
        pitch_inertia_measured = 0;
        pitch_ff_speed_f = 0.0f;
        pitch_ff_speed_prev = 0.0f;
        pitch_debug_ff = 0.0f;
        pitch_limit_warn = 0;
        pitch_limit_brake = 0;
        pitch_stop_dist = 0.0f;
        pitch_debug_angle_err = 0.0f;
        pitch_debug_speed_err = 0.0f;
        pitch_debug_speed_ref = 0.0f;
        pitch_debug_torque = 0.0f;
        pitch_vel_f = 0.0f;
        pitch_debug_velocity_f = 0.0f;
    }
    else
    {
        const float max_speed = fabsf(pitch_angle_max_speed); // 外环输出限幅，rad/s
        const float max_torque = fabsf(pitch_torque_max);    // 内环输出限幅，N·m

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

        if (pitch_inertia_test)
        {
            const uint32_t now_ms = (uint32_t)DWT_GetTimeline_ms();
            float torque_norm = 0.0f; // 归一化输出力矩，上为正，N·m
            if (pitch_inertia_state == PITCH_INERTIA_IDLE)
            {
                pitch_inertia_done = 0;
                pitch_inertia_alpha = 0.0f;
                pitch_inertia_j = 0.0f;
                pitch_inertia_j_avg = 0.0f;
                pitch_inertia_group = 1;
                pitch_inertia_t0_valid = 0;
                pitch_inertia_done_cnt = 0;
                pitch_inertia_j_sum = 0.0f;
                pitch_inertia_j_cnt = 0;
                pitch_inertia_measured = 0;
                pitch_inertia_start_ms = now_ms;
                pitch_inertia_state = PITCH_INERTIA_WAIT;
            }
            switch (pitch_inertia_state)
            {
            case PITCH_INERTIA_WAIT:
                torque_norm = 0.0f;
                if (now_ms - pitch_inertia_start_ms >= PITCH_INERTIA_START_DELAY_MS)
                {
                    pitch_inertia_start_angle = angle;
                    pitch_inertia_push_ms = now_ms;
                    pitch_inertia_t0_valid = 0;
                    pitch_inertia_measured = 0;
                    pitch_inertia_state = PITCH_INERTIA_PUSH;
                }
                break;
            case PITCH_INERTIA_PUSH:
                torque_norm = pitch_inertia_torque;
                if (!pitch_inertia_t0_valid && velocity >= pitch_inertia_v0)
                {
                    pitch_inertia_t0_valid = 1;
                    pitch_inertia_t0_ms = now_ms;
                }
                if (!pitch_inertia_measured && pitch_inertia_t0_valid && velocity >= pitch_inertia_v1)
                {
                    pitch_inertia_t1_ms = now_ms;
                    const uint32_t dt_ms = pitch_inertia_t1_ms - pitch_inertia_t0_ms;
                    if (dt_ms > 0)
                    {
                        pitch_inertia_alpha =
                            (pitch_inertia_v1 - pitch_inertia_v0) / ((float)dt_ms * 0.001f);
                        const float net = pitch_inertia_torque -
                                          pitch_inertia_gravity -
                                          pitch_inertia_friction; // 净加速力矩，N·m
                        pitch_inertia_j = net / pitch_inertia_alpha;
                        pitch_inertia_j_sum += pitch_inertia_j;
                        pitch_inertia_j_cnt++;
                    }
                    pitch_inertia_measured = 1;
                    pitch_inertia_done_cnt++;
                    if (!pitch_inertia_hold)
                    {
                        torque_norm = 0.0f;
                        pitch_inertia_settle_ms = now_ms;
                        pitch_inertia_state = PITCH_INERTIA_SETTLE;
                    }
                }
                else if (!pitch_inertia_hold &&
                         (now_ms - pitch_inertia_push_ms >= PITCH_INERTIA_TIMEOUT_MS ||
                          angle - pitch_inertia_start_angle >= PITCH_INERTIA_MAX_TRAVEL ||
                          velocity >= PITCH_INERTIA_MAX_SPEED))
                {
                    pitch_inertia_done_cnt++; // 超时/超限，本组不计数
                    torque_norm = 0.0f;
                    pitch_inertia_settle_ms = now_ms;
                    pitch_inertia_state = PITCH_INERTIA_SETTLE;
                }
                break;
            case PITCH_INERTIA_SETTLE:
                torque_norm = 0.0f;
                if ((now_ms - pitch_inertia_settle_ms >= PITCH_INERTIA_SETTLE_MS &&
                     fabsf(velocity) < 0.05f) ||
                    now_ms - pitch_inertia_settle_ms >= 2500u)
                {
                    if (pitch_inertia_done_cnt >= PITCH_INERTIA_GROUPS)
                    {
                        pitch_inertia_j_avg = (pitch_inertia_j_cnt > 0)
                                                  ? pitch_inertia_j_sum / (float)pitch_inertia_j_cnt
                                                  : 0.0f;
                        pitch_inertia_done = 1;
                        pitch_inertia_state = PITCH_INERTIA_DONE;
                    }
                    else
                    {
                        pitch_inertia_group = pitch_inertia_done_cnt + 1;
                        pitch_inertia_start_angle = angle;
                        pitch_inertia_push_ms = now_ms;
                        pitch_inertia_t0_valid = 0;
                        pitch_inertia_measured = 0;
                        pitch_inertia_state = PITCH_INERTIA_PUSH;
                    }
                }
                break;
            case PITCH_INERTIA_DONE:
            default:
                torque_norm = 0.0f;
                break;
            }
            DMMotorEnable(pitch_motor);
            DMMotorSetRef(pitch_motor, (float)pitch_sign * torque_norm);
            pitch_debug_angle_err = 0.0f;
            pitch_debug_speed_ref = 0.0f;
            pitch_debug_speed_err = 0.0f;
            pitch_debug_torque = (float)pitch_sign * torque_norm;
        }
        else if (pitch_ramp_test)
        {
            pitch_inertia_state = PITCH_INERTIA_IDLE; // 非惯量模式复位
            const uint32_t now_ms = (uint32_t)DWT_GetTimeline_ms();
            float torque_norm = 0.0f; // 归一化输出力矩，上为正，N·m
            if (pitch_ramp_state == PITCH_RAMP_IDLE)
            {
                pitch_ramp_torque = 0.0f;
                pitch_ramp_up_sum = 0.0f;
                pitch_ramp_down_sum = 0.0f;
                pitch_ramp_completed_groups = 0;
                pitch_ramp_up_last = 0.0f;
                pitch_ramp_down_last = 0.0f;
                pitch_ramp_up_avg = 0.0f;
                pitch_ramp_down_avg = 0.0f;
                pitch_ramp_gravity = 0.0f;
                pitch_ramp_friction = 0.0f;
                pitch_ramp_done = 0;
                pitch_ramp_up_fail_last = 0;
                pitch_ramp_down_fail_last = 0;
                pitch_ramp_up_valid_cnt = 0;
                pitch_ramp_down_valid_cnt = 0;
                pitch_ramp_move_ticks = 0;
                pitch_ramp_group = 1;
                pitch_ramp_start_ms = now_ms;
                pitch_ramp_state = PITCH_RAMP_WAIT;
            }

            switch (pitch_ramp_state)
            {
            case PITCH_RAMP_WAIT:
                torque_norm = 0.0f;
                if (now_ms - pitch_ramp_start_ms >= PITCH_RAMP_START_DELAY_MS)
                {
                    pitch_ramp_torque = 0.0f;
                    pitch_ramp_start_angle = angle;
                    pitch_ramp_state = PITCH_RAMP_UP;
                }
                break;
            case PITCH_RAMP_UP:
                pitch_ramp_torque += PITCH_RAMP_RATE * 0.002f;
                if (pitch_ramp_torque > max_torque)
                    pitch_ramp_torque = max_torque;
                torque_norm = pitch_ramp_torque;
                if (angle - pitch_ramp_start_angle > PITCH_RAMP_MOVE_THRESHOLD)
                {
                    if (pitch_ramp_move_ticks < 255)
                        pitch_ramp_move_ticks++;
                }
                else
                {
                    pitch_ramp_move_ticks = 0;
                }
                if (pitch_ramp_move_ticks >= PITCH_RAMP_CONFIRM_TICKS)
                {
                    pitch_ramp_up_last = pitch_ramp_torque;
                    pitch_ramp_up_sum += pitch_ramp_torque;
                    pitch_ramp_up_valid_cnt++;
                    pitch_ramp_up_fail_last = 0;
                    pitch_ramp_torque = 0.0f;
                    torque_norm = 0.0f;
                    pitch_ramp_move_ticks = 0;
                    pitch_ramp_state = PITCH_RAMP_UP_PAUSE;
                    pitch_ramp_pause_ms = now_ms;
                }
                else if (pitch_ramp_torque >= max_torque)
                {
                    // 达到力矩上限仍未确认转动：记失败标志，不计入平均
                    pitch_ramp_up_fail_last = 1;
                    pitch_ramp_torque = 0.0f;
                    torque_norm = 0.0f;
                    pitch_ramp_move_ticks = 0;
                    pitch_ramp_state = PITCH_RAMP_UP_PAUSE;
                    pitch_ramp_pause_ms = now_ms;
                }
                break;
            case PITCH_RAMP_UP_PAUSE:
                torque_norm = 0.0f;
                if (now_ms - pitch_ramp_pause_ms >= PITCH_RAMP_SETTLE_MS)
                {
                    pitch_ramp_torque = 0.0f;
                    pitch_ramp_move_ticks = 0;
                    pitch_ramp_start_angle = angle;
                    pitch_ramp_state = PITCH_RAMP_DOWN;
                }
                break;
            case PITCH_RAMP_DOWN:
                pitch_ramp_torque -= PITCH_RAMP_RATE * 0.002f;
                if (pitch_ramp_torque < -max_torque)
                    pitch_ramp_torque = -max_torque;
                torque_norm = pitch_ramp_torque;
                if (pitch_ramp_start_angle - angle > PITCH_RAMP_MOVE_THRESHOLD)
                {
                    if (pitch_ramp_move_ticks < 255)
                        pitch_ramp_move_ticks++;
                }
                else
                {
                    pitch_ramp_move_ticks = 0;
                }
                if (pitch_ramp_move_ticks >= PITCH_RAMP_CONFIRM_TICKS)
                {
                    pitch_ramp_down_last = pitch_ramp_torque;
                    pitch_ramp_down_sum += pitch_ramp_torque;
                    pitch_ramp_down_valid_cnt++;
                    pitch_ramp_down_fail_last = 0;
                    pitch_ramp_move_ticks = 0;
                    pitch_ramp_completed_groups++;
                    pitch_ramp_torque = 0.0f;
                    torque_norm = 0.0f;
                    if (pitch_ramp_completed_groups >= PITCH_RAMP_GROUPS)
                    {
                        pitch_ramp_up_avg = (pitch_ramp_up_valid_cnt > 0)
                                                ? pitch_ramp_up_sum / (float)pitch_ramp_up_valid_cnt
                                                : 0.0f;
                        pitch_ramp_down_avg = (pitch_ramp_down_valid_cnt > 0)
                                                  ? pitch_ramp_down_sum / (float)pitch_ramp_down_valid_cnt
                                                  : 0.0f;
                        pitch_ramp_gravity = 0.5f * (pitch_ramp_up_avg + pitch_ramp_down_avg);
                        pitch_ramp_friction = 0.5f * (pitch_ramp_up_avg - pitch_ramp_down_avg);
                        pitch_ramp_done = 1;
                        pitch_ramp_state = PITCH_RAMP_DONE;
                    }
                    else
                    {
                        pitch_ramp_group = pitch_ramp_completed_groups + 1;
                        pitch_ramp_state = PITCH_RAMP_DOWN_PAUSE;
                        pitch_ramp_pause_ms = now_ms;
                    }
                }
                else if (pitch_ramp_torque <= -max_torque)
                {
                    pitch_ramp_down_fail_last = 1;
                    pitch_ramp_move_ticks = 0;
                    pitch_ramp_completed_groups++;
                    pitch_ramp_torque = 0.0f;
                    torque_norm = 0.0f;
                    if (pitch_ramp_completed_groups >= PITCH_RAMP_GROUPS)
                    {
                        pitch_ramp_up_avg = (pitch_ramp_up_valid_cnt > 0)
                                                ? pitch_ramp_up_sum / (float)pitch_ramp_up_valid_cnt
                                                : 0.0f;
                        pitch_ramp_down_avg = (pitch_ramp_down_valid_cnt > 0)
                                                  ? pitch_ramp_down_sum / (float)pitch_ramp_down_valid_cnt
                                                  : 0.0f;
                        pitch_ramp_gravity = 0.5f * (pitch_ramp_up_avg + pitch_ramp_down_avg);
                        pitch_ramp_friction = 0.5f * (pitch_ramp_up_avg - pitch_ramp_down_avg);
                        pitch_ramp_done = 1;
                        pitch_ramp_state = PITCH_RAMP_DONE;
                    }
                    else
                    {
                        pitch_ramp_group = pitch_ramp_completed_groups + 1;
                        pitch_ramp_state = PITCH_RAMP_DOWN_PAUSE;
                        pitch_ramp_pause_ms = now_ms;
                    }
                }
                break;
            case PITCH_RAMP_DOWN_PAUSE:
                torque_norm = 0.0f;
                if (now_ms - pitch_ramp_pause_ms >= PITCH_RAMP_SETTLE_MS)
                {
                    pitch_ramp_torque = 0.0f;
                    pitch_ramp_move_ticks = 0;
                    pitch_ramp_start_angle = angle;
                    pitch_ramp_state = PITCH_RAMP_UP;
                }
                break;
            case PITCH_RAMP_DONE:
            default:
                torque_norm = 0.0f;
                break;
            }

            DMMotorEnable(pitch_motor);
            DMMotorSetRef(pitch_motor, (float)pitch_sign * torque_norm);
            pitch_debug_angle_err = 0.0f;
            pitch_debug_speed_ref = 0.0f;
            pitch_debug_speed_err = 0.0f;
            pitch_debug_torque = (float)pitch_sign * torque_norm;
        }
        else
        {
            pitch_ramp_state = PITCH_RAMP_IDLE; // 非斜坡模式复位
            pitch_inertia_state = PITCH_INERTIA_IDLE;
            float speed_ref; // 当前速度目标，rad/s
            if (pitch_speed_test)
            {
                const uint32_t now_ms = (uint32_t)DWT_GetTimeline_ms();
                if (pitch_speed_test_state == PITCH_SPEED_TEST_IDLE)
                {
                    pitch_speed_test_state = PITCH_SPEED_TEST_WAIT;
                    pitch_speed_test_result = 0;
                    pitch_speed_test_start_ms = now_ms;
                    pitch_speed_test_ok_ms = now_ms;
                }
                switch (pitch_speed_test_state)
                {
                case PITCH_SPEED_TEST_WAIT:
                    speed_ref = 0.0f;
                    if (now_ms - pitch_speed_test_start_ms >= PITCH_SPEED_TEST_START_DELAY_MS)
                    {
                        pitch_speed_test_ok_ms = now_ms;
                        pitch_speed_test_state = PITCH_SPEED_TEST_RUN;
                    }
                    break;
                case PITCH_SPEED_TEST_RUN:
                    speed_ref = pitch_speed_test_gear;
                    if (fabsf(speed_ref - pitch_vel_f) < PITCH_SPEED_TEST_TOL)
                    {
                        if (now_ms - pitch_speed_test_ok_ms >= PITCH_SPEED_TEST_STABLE_MS)
                        {
                            pitch_speed_test_result = 1; // 追上并稳定
                            pitch_speed_test_state = PITCH_SPEED_TEST_BRAKE;
                        }
                    }
                    else
                    {
                        pitch_speed_test_ok_ms = now_ms;
                    }
                    if (angle >= pitch_warn_angle_max)
                    {
                        pitch_speed_test_result = 2; // 撞上限预警线
                        pitch_speed_test_state = PITCH_SPEED_TEST_BRAKE;
                    }
                    break;
                case PITCH_SPEED_TEST_BRAKE:
                    speed_ref = 0.0f;
                    if (fabsf(velocity) < 0.03f)
                        pitch_speed_test_state = PITCH_SPEED_TEST_DONE;
                    break;
                case PITCH_SPEED_TEST_DONE:
                default:
                    speed_ref = 0.0f;
                    break;
                }
                pitch_target_angle = angle; // 直通测试时目标跟随当前角度，切回串级无冲击
                pitch_debug_angle_err = 0.0f;
            }
            else
            {
                if (pitch_sine_test)
                {
                    const uint32_t now_ms = (uint32_t)DWT_GetTimeline_ms();
                    if (!pitch_sine_started)
                    {
                        pitch_sine_started = 1;
                        pitch_sine_t0_ms = now_ms;
                    }
                    const float ts = (float)(now_ms - pitch_sine_t0_ms) * 0.001f; // 正弦已运行时间，s
                    pitch_target_angle = pitch_sine_amp * sinf(6.283185307f * pitch_sine_hz * ts); // 正弦目标角度，rad
                }
                else if (pitch_step_test)
                {
                    const uint32_t now_ms = (uint32_t)DWT_GetTimeline_ms();
                    if (!pitch_step_started)
                    {
                        pitch_step_started = 1;
                        pitch_step_sign = 1;
                        pitch_step_last_ms = now_ms;
                    }
                    if (now_ms - pitch_step_last_ms >= PITCH_STEP_HOLD_MS)
                    {
                        pitch_step_last_ms = now_ms;
                        pitch_step_sign = -pitch_step_sign;
                    }
                    pitch_target_angle = (pitch_step_sign > 0) ? PITCH_STEP_AMPLITUDE : -PITCH_STEP_AMPLITUDE;
                }
                speed_ref = PIDCalculate(&pitch_angle_pid, angle, pitch_target_angle);
                pitch_debug_angle_err = pitch_target_angle - angle;
            }

            {
                const float kv = 0.002f / (0.002f + PITCH_VEL_FILTER_TAU_S);
                pitch_vel_f += kv * (velocity - pitch_vel_f); // 速度反馈低通，抑制量化噪声
                pitch_debug_velocity_f = pitch_vel_f;
            }
            const float vel_pid = PitchNotch(pitch_vel_f); // 送进 PID 的速度：过 47 Hz 陷波
            pitch_debug_velocity_pid = vel_pid;
            const float torque_pid = PIDCalculate(&pitch_speed_pid, vel_pid, speed_ref);

            // 前馈补偿：重力 + 摩擦 + 加速度
            float ff_torque = 0.0f; // 归一化前馈力矩，上正，N·m
            if (pitch_ff_enable)
            {
                ff_torque += pitch_ff_g_sin * sinf(angle) + pitch_ff_g_cos * cosf(angle); // 重力补偿（拟合曲线）
                // 摩擦前馈跟速度走（实测 0.2→0.27，0.4→0.31，随速度上升，斜率 +0.20）。
                // 喂它未滤波的原始速度 velocity：滤波会让速度项落后。
                if (speed_ref > PITCH_FF_SPEED_DEADBAND || speed_ref < -PITCH_FF_SPEED_DEADBAND)
                {
                    float f_fric = pitch_ff_friction_hi + pitch_ff_friction_b * fabsf(velocity); // 当前速度下的摩擦前馈，N·m
                    if (f_fric < pitch_ff_friction_lo)
                        f_fric = pitch_ff_friction_lo;                                      // 下限
                    ff_torque += (speed_ref > 0.0f) ? f_fric : -f_fric;
                }
                // 起步突跳：目标速度刚从死区里起来（或反向）时，一直给额外力矩，直到速度真的起来再立刻收掉。
                // 只用“目标起步”和“有没有动”两个二值判断，不跟着速度连续调摩擦，所以不会变负阻尼。
                {
                    const uint32_t now_ms = (uint32_t)DWT_GetTimeline_ms();
                    if (fabsf(speed_ref) <= PITCH_FF_SPEED_DEADBAND)
                    {
                        pitch_ff_kick_active = 0; // 目标回到 0，收掉
                        pitch_ff_kick = 0.0f;
                    }
                    else if (fabsf(pitch_ff_ref_prev) <= PITCH_FF_SPEED_DEADBAND ||
                             speed_ref * pitch_ff_ref_prev < 0.0f)
                    {
                        pitch_ff_kick_active = 1; // 起步/反向，开始给
                        pitch_ff_kick_t0_ms = now_ms;
                        pitch_ff_kick = (speed_ref > 0.0f ? 1.0f : -1.0f) * pitch_ff_kick_torque;
                    }
                    else if (pitch_ff_kick_active)
                    {
                        const uint8_t moved = fabsf(pitch_vel_f) > PITCH_FF_KICK_DONE_V; // 速度真的起来了
                        const uint8_t timeout = (now_ms - pitch_ff_kick_t0_ms) >= PITCH_FF_KICK_TIMEOUT_MS;
                        if (moved || timeout)
                            pitch_ff_kick_active = 0; // 起来了：进入下面的衰减，不硬切
                    }
                    else
                    {
                        // 动起来后：静摩擦差按时间常数衰减到 0（硬切会在切换点抖一下）
                        pitch_ff_kick *= 0.002f / (0.002f + pitch_ff_kick_decay_tau_s);
                        if (fabsf(pitch_ff_kick) < 1e-4f)
                            pitch_ff_kick = 0.0f;
                    }
                    pitch_ff_ref_prev = speed_ref;
                    ff_torque += pitch_ff_kick;
                }
                if (pitch_ff_accel_enable)
                {
                    const float k = 0.002f / (0.002f + PITCH_FF_ALPHA_TAU_S);
                    pitch_ff_speed_f += k * (speed_ref - pitch_ff_speed_f);
                    float alpha_ref = (pitch_ff_speed_f - pitch_ff_speed_prev) / 0.002f; // 参考角加速度，rad/s²
                    pitch_ff_speed_prev = pitch_ff_speed_f;
                    if (alpha_ref > PITCH_FF_ALPHA_MAX)
                        alpha_ref = PITCH_FF_ALPHA_MAX;
                    else if (alpha_ref < -PITCH_FF_ALPHA_MAX)
                        alpha_ref = -PITCH_FF_ALPHA_MAX;
                    ff_torque += pitch_ff_inertia * alpha_ref;
                }
            }

            float torque = torque_pid + ff_torque; // PID + 前馈，归一化上正，N·m
            if (torque > max_torque)
                torque = max_torque;
            else if (torque < -max_torque)
                torque = -max_torque;

            // 限位预警与刹车：s_stop = v²/(2a) + |v|·T_delay
            {
                const float a_brake =
                    (pitch_brake_torque - pitch_ff_gravity_max - pitch_ff_friction) / pitch_ff_inertia;
                if (a_brake > 1.0f)
                {
                    pitch_limit_a_brake = a_brake;
                    const float stop_full =
                        (max_speed * max_speed) / (2.0f * a_brake) + max_speed * pitch_limit_delay_s;
                    pitch_warn_angle_max = pitch_limit_max - (stop_full + pitch_limit_margin);
                    pitch_warn_angle_min = pitch_limit_min + (stop_full + pitch_limit_margin);
                    pitch_limit_warn = 0; // 预警线已停用（只在速度测试里判，现在走串级）

                    const float v = fabsf(velocity);
                    pitch_stop_dist = (v * v) / (2.0f * a_brake) + v * pitch_limit_delay_s;
                    const uint8_t speed_test_brake =
                        (pitch_speed_test && pitch_speed_test_state == PITCH_SPEED_TEST_BRAKE) ? 1 : 0;
                    // 只在朝限位运动时判刹车，从限位出发向上/下不误触
                    const uint8_t brake_near_max =
                        (pitch_limit_max - angle <= pitch_stop_dist) && (velocity > 0.01f);
                    const uint8_t brake_near_min =
                        (angle - pitch_limit_min <= pitch_stop_dist) && (velocity < -0.01f);
                    if (speed_test_brake || brake_near_max || brake_near_min)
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
            }

            DMMotorEnable(pitch_motor);
            DMMotorSetRef(pitch_motor, (float)pitch_sign * torque);

            pitch_debug_speed_ref = speed_ref;
            pitch_debug_speed_err = speed_ref - velocity;
            pitch_debug_torque = (float)pitch_sign * torque;
            pitch_debug_ff = (float)pitch_sign * ff_torque;
        }
    }

    gimbal_debug_pitch_position = angle;
    gimbal_debug_pitch_velocity = velocity;
    gimbal_debug_pitch_raw_position = raw_angle;
    gimbal_debug_pitch_raw_velocity = raw_velocity;
    gimbal_debug_pitch_online = online;
    gimbal_debug_loop_cnt++;                        // 心跳：每拍 +1（500 Hz），两次读它不变 = 任务没在跑
    gimbal_debug_stage = (uint8_t)pitch_ramp_state; // 斜坡状态机阶段（非斜坡模式恒为 0）
}

/* 低频任务：收发消息与 yaw 零力矩；pitch 的控制由 GimbalControlTask 单独跑。 */
void GimbalTask(void)
{
    if (gimbal_sub != NULL)
        SubGetMessage(gimbal_sub, (void *)&gimbal_cmd_recv);

    DMMotorStop(yaw_motor); // yaw 暂不控制，保持零力矩

    gimbal_debug_yaw_position = yaw_motor->measure.position;
    gimbal_debug_yaw_velocity = yaw_motor->measure.velocity;
    gimbal_debug_yaw_online = yaw_motor->measure.init_flag;

    gimbal_feedback_data.yaw_motor_single_round_angle = 0; // 暂不回传 yaw 角度
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}
