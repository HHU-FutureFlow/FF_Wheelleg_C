#include "shoot_friction.h"
#include "robot_def.h"
#include "n630.h"
#include "general_def.h"
#include "message_center.h"
#include "daemon.h"

#include <math.h>

#if SHOOT_FRICTION_ENABLE /* 与 friction_c620.c 的 C620 版二选一（同名 dbg_fric_* 变量不能同时定义） */

/* ===== 电调侧对应配置（VESC Tool → App Settings → CAN） ===== */
#define SHOOT_FRICTION_CAN_HANDLE (&hcan1) /* 云台板 CAN1（1 Mbps），电调 CAN baud 也要设 1M */
#define SHOOT_FRICTION_VESC_ID_LEFT 1u
#define SHOOT_FRICTION_VESC_ID_RIGHT 2u

/* 摩擦轮反向对转：右轮目标取负（N630 驱动默认把 motor_reverse_flag 设为 REVERSE，实际方向反了改这里） */
#define SHOOT_FRICTION_RIGHT_SIGN (-1.0f)

/* M3508 极对数：ERPM = 机械 RPM × 7 */
#define SHOOT_FRICTION_POLE_PAIRS 7.0f

/* 主板侧速度环默认参数，沿用 Omni-main 云台摩擦轮（N630 驱动只开速度环，输出直接是电流指令） */
#define SHOOT_FRICTION_SPEED_KP 8.0f
#define SHOOT_FRICTION_SPEED_KI 0.5f
#define SHOOT_FRICTION_SPEED_INT_LIMIT 10000.0f
#define SHOOT_FRICTION_SPEED_MAX_OUT 15000.0f

/* 在线覆盖转速上限，机械 deg/s（同 Omni：M3508 空载约 54000 deg/s，留少量裕量） */
#define FRIC_SPEED_OVR_MAX 55000.0f

static N630MotorInstance *friction_l, *friction_r;
static Subscriber_t *shoot_sub;
static Publisher_t *shoot_pub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv;
static Shoot_Upload_Data_s shoot_feedback_data;
static float friction_target_erpm[2]; /* 0=左 1=右，目标 ERPM */

/* ===== 在线转速覆盖通道（同 Omni-main 云台）：调弹速免重编译 =====
 * 用法：先写 fric_speed_ovr_dps（电机轴 deg/s）→ 再置 fric_speed_ovr_en=1；
 *       恢复默认：置 fric_speed_ovr_en=0。 */
volatile uint8_t fric_speed_ovr_en = 0;
volatile float fric_speed_ovr_dps = 0.0f;
volatile float dbg_fric_speed_ovr_applied = 0.0f;

/* ===== 观测变量（同 Omni-main 云台命名） ===== */
volatile float dbg_fric_l_speed = 0.0f, dbg_fric_r_speed = 0.0f;
volatile float dbg_fric_l_ref = 0.0f, dbg_fric_r_ref = 0.0f;
volatile float dbg_fric_l_cur = 0.0f, dbg_fric_r_cur = 0.0f;
volatile float dbg_fric_l_out = 0.0f, dbg_fric_r_out = 0.0f;

/* 机械 deg/s → ERPM：ERPM = (deg/s ÷ 6) × 极对数 */
static float MechDpsToErpm(float mech_dps)
{
    return mech_dps / RPM_2_ANGLE_PER_SEC * SHOOT_FRICTION_POLE_PAIRS;
}

static void ShootFrictionApplyRefs(void)
{
    /* N630 驱动的速度反馈 speed_aps 单位是 电角度 deg/s = ERPM × 6，参考值与之同单位 */
    if (friction_l != NULL)
        N630MotorSetRef(friction_l, friction_target_erpm[0] * RPM_2_ANGLE_PER_SEC);
    if (friction_r != NULL)
        N630MotorSetRef(friction_r, friction_target_erpm[1] * RPM_2_ANGLE_PER_SEC);
}

void ShootFrictionInit(void)
{
    Motor_Init_Config_s cfg = {
        .can_init_config = {
            .can_handle = SHOOT_FRICTION_CAN_HANDLE,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = SHOOT_FRICTION_SPEED_KP,
                .Ki = SHOOT_FRICTION_SPEED_KI,
                .Kd = 0.0f,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = SHOOT_FRICTION_SPEED_INT_LIMIT,
                .MaxOut = SHOOT_FRICTION_SPEED_MAX_OUT,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = N630,
    };

#if SHOOT_FRICTION_SINGLE_ID == 0 || SHOOT_FRICTION_SINGLE_ID == 1
    cfg.can_init_config.tx_id = SHOOT_FRICTION_VESC_ID_LEFT;
    friction_l = N630MotorInit(&cfg);
#endif
#if SHOOT_FRICTION_SINGLE_ID == 0 || SHOOT_FRICTION_SINGLE_ID == 2
    cfg.can_init_config.tx_id = SHOOT_FRICTION_VESC_ID_RIGHT;
    friction_r = N630MotorInit(&cfg);
#endif

    friction_target_erpm[0] = friction_target_erpm[1] = 0.0f;
    if (friction_l != NULL)
        N630MotorStop(friction_l);
    if (friction_r != NULL)
        N630MotorStop(friction_r);

    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_cmd_recv.shoot_mode = SHOOT_OFF;
    shoot_cmd_recv.friction_mode = FRICTION_OFF;
    shoot_feedback_data = (Shoot_Upload_Data_s){0};
}

void ShootFrictionEnable(void)
{
    if (friction_l != NULL)
        N630MotorEnable(friction_l);
    if (friction_r != NULL)
        N630MotorEnable(friction_r);
}

void ShootFrictionStop(void)
{
    friction_target_erpm[0] = friction_target_erpm[1] = 0.0f;
    ShootFrictionApplyRefs();
    if (friction_l != NULL)
        N630MotorStop(friction_l);
    if (friction_r != NULL)
        N630MotorStop(friction_r);
}

void ShootFrictionSetTargetErpmLR(float left_erpm, float right_erpm)
{
    friction_target_erpm[0] = left_erpm;
    friction_target_erpm[1] = right_erpm;
    ShootFrictionApplyRefs();
}

void ShootFrictionSetTargetMechDps(float mech_dps)
{
    const float erpm = MechDpsToErpm(mech_dps);
    ShootFrictionSetTargetErpm(erpm);
}

void ShootFrictionSetTargetErpm(float erpm)
{
    ShootFrictionSetTargetErpmLR(erpm, SHOOT_FRICTION_RIGHT_SIGN * erpm);
}

/* 刷新观测镜像（EP 可看）：机械 deg/s、电流计数、速度环输出 */
static void ShootFrictionUpdateDebug(void)
{
    if (friction_l != NULL)
    {
        dbg_fric_l_speed = friction_l->measure.speed_aps / SHOOT_FRICTION_POLE_PAIRS;
        dbg_fric_l_ref = friction_target_erpm[0] / SHOOT_FRICTION_POLE_PAIRS * RPM_2_ANGLE_PER_SEC;
        dbg_fric_l_cur = (float)friction_l->measure.real_current;
        dbg_fric_l_out = friction_l->motor_controller.speed_PID.Output;
    }
    if (friction_r != NULL)
    {
        dbg_fric_r_speed = friction_r->measure.speed_aps / SHOOT_FRICTION_POLE_PAIRS;
        dbg_fric_r_ref = friction_target_erpm[1] / SHOOT_FRICTION_POLE_PAIRS * RPM_2_ANGLE_PER_SEC;
        dbg_fric_r_cur = (float)friction_r->measure.real_current;
        dbg_fric_r_out = friction_r->motor_controller.speed_PID.Output;
    }
}

void ShootFrictionTask(void)
{
    static float dps;
#if SHOOT_FRICTION_TEST_ERPM != 0
    /* 台架无遥控直通测试：忽略 shoot_cmd，直接使能并输出固定目标电转速（ERPM） */
    ShootFrictionEnable();
    ShootFrictionSetTargetErpm((float)SHOOT_FRICTION_TEST_ERPM);
#else
    /* 未收到新消息时 shoot_cmd_recv 保留上一帧（SubGetMessage 无数据不写） */
    SubGetMessage(shoot_sub, &shoot_cmd_recv);

    /* 同 Omni：shoot_mode=SHOOT_OFF 急停，否则使能 */
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
        ShootFrictionStop();
    else
        ShootFrictionEnable();

    if (shoot_cmd_recv.friction_mode == FRICTION_ON)
    {
        /* 同 Omni：按弹速档位选目标转速（电机轴机械 deg/s），需实测后填入 */
        switch (shoot_cmd_recv.bullet_speed)
        {
        case SMALL_AMU_15:
            dps = FRICTION_SPEED_REF_15;
            break;
        case SMALL_AMU_18:
            dps = FRICTION_SPEED_REF_18;
            break;
        case SMALL_AMU_30:
            dps = FRICTION_SPEED_REF_30;
            break;
        default: /* 未接入裁判系统弹速时按 30 m/s 档预转 */
            dps = FRICTION_SPEED_REF_30;
            break;
        }

        /* 在线转速覆盖：位于 switch 之后；en=1 且非 NaN 才覆盖；±Inf 由 clamp 收敛 */
        if (fric_speed_ovr_en && (fric_speed_ovr_dps == fric_speed_ovr_dps))
        {
            float ovr_dps = fric_speed_ovr_dps;
            if (ovr_dps > FRIC_SPEED_OVR_MAX)
                ovr_dps = FRIC_SPEED_OVR_MAX;
            if (ovr_dps < -FRIC_SPEED_OVR_MAX)
                ovr_dps = -FRIC_SPEED_OVR_MAX;
            dps = ovr_dps;
            dbg_fric_speed_ovr_applied = ovr_dps;
        }
        else
        {
            dbg_fric_speed_ovr_applied = 0.0f;
        }
        ShootFrictionSetTargetMechDps(dps);
    }
    else /* 关闭摩擦轮：目标恒为 0 */
    {
        ShootFrictionSetTargetMechDps(0.0f);
        dbg_fric_speed_ovr_applied = 0.0f;
    }
#endif

    ShootFrictionUpdateDebug();
    if (shoot_pub != NULL)
        PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
}

#endif /* SHOOT_FRICTION_ENABLE */
