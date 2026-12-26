#include "friction_c620.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "general_def.h"
#include "message_center.h"
#include "bsp_dwt.h"

#define FRICTION_C620_CAN_HANDLE (&hcan1) /* 云台板 CAN1（1 Mbps，C620 固定 1 Mbps） */
#define FRICTION_C620_ESC_ID_LEFT 1u      /* C620 设定的 ID：左轮 1、右轮 4 */
#define FRICTION_C620_ESC_ID_RIGHT 4u

/* 反向对转：右轮目标取负（若实际同向，改这里取正） */
#define FRICTION_C620_RIGHT_SIGN (-1.0f)

/* 主板侧速度环默认参数，沿用 Omni-main 云台摩擦轮 / N630 版 */
#define FRICTION_C620_SPEED_KP 8.0f
#define FRICTION_C620_SPEED_KI 0.5f
#define FRICTION_C620_SPEED_INT_LIMIT 10000.0f
#define FRICTION_C620_SPEED_MAX_OUT 15000.0f

/* 在线覆盖转速上限，机械 deg/s（同 Omni：M3508 空载约 54000 deg/s，留少量裕量） */
#define FRIC_SPEED_OVR_MAX 55000.0f

/* 不 static：单电调台架（SINGLE_ID=1）时 friction_r 恒为 NULL，编译器会据此删掉右侧分支与 dbg_fric_r_* 变量 */
DJIMotorInstance *friction_l, *friction_r;
static Subscriber_t *shoot_sub;
static Publisher_t *shoot_pub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv;
static Shoot_Upload_Data_s shoot_feedback_data;
static float friction_target_dps[2]; /* 0=左 1=右，目标机械角速度 deg/s（电机轴） */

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

static void FrictionC620ApplyRefs(void)
{
    /* DJI 电调的反馈转速是转子机械 rpm，框架 speed_aps = rpm × 6 即 机械 deg/s，
     * 所以参考值直接就是目标机械 deg/s（VESC/N630 才有 ERPM×6 的电角度换算） */
    if (friction_l != NULL)
        DJIMotorSetRef(friction_l, friction_target_dps[0]);
    if (friction_r != NULL)
        DJIMotorSetRef(friction_r, friction_target_dps[1]);
}

void FrictionC620Init(void)
{
    Motor_Init_Config_s cfg = {
        .can_init_config = {
            .can_handle = FRICTION_C620_CAN_HANDLE,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = FRICTION_C620_SPEED_KP,
                .Ki = FRICTION_C620_SPEED_KI,
                .Kd = 0.0f,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = FRICTION_C620_SPEED_INT_LIMIT,
                .MaxOut = FRICTION_C620_SPEED_MAX_OUT,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = M3508,
    };

#if FRICTION_C620_SINGLE_ID == 0 || FRICTION_C620_SINGLE_ID == 1
    cfg.can_init_config.tx_id = FRICTION_C620_ESC_ID_LEFT;
    friction_l = DJIMotorInit(&cfg);
#endif
#if FRICTION_C620_SINGLE_ID == 0 || FRICTION_C620_SINGLE_ID == 2
    cfg.can_init_config.tx_id = FRICTION_C620_ESC_ID_RIGHT;
    friction_r = DJIMotorInit(&cfg);
#endif

    friction_target_dps[0] = friction_target_dps[1] = 0.0f;
    if (friction_l != NULL)
        DJIMotorStop(friction_l);
    if (friction_r != NULL)
        DJIMotorStop(friction_r);

    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_cmd_recv.shoot_mode = SHOOT_OFF;
    shoot_cmd_recv.friction_mode = FRICTION_OFF;
    shoot_feedback_data = (Shoot_Upload_Data_s){0};
}

void FrictionC620Enable(void)
{
    if (friction_l != NULL)
        DJIMotorEnable(friction_l);
    if (friction_r != NULL)
        DJIMotorEnable(friction_r);
}

void FrictionC620Stop(void)
{
    friction_target_dps[0] = friction_target_dps[1] = 0.0f;
    FrictionC620ApplyRefs();
    if (friction_l != NULL)
        DJIMotorStop(friction_l);
    if (friction_r != NULL)
        DJIMotorStop(friction_r);
}

void FrictionC620SetTargetDpsLR(float left_dps, float right_dps)
{
    friction_target_dps[0] = left_dps;
    friction_target_dps[1] = right_dps;
    FrictionC620ApplyRefs();
}

void FrictionC620SetTargetDps(float dps)
{
    FrictionC620SetTargetDpsLR(dps, FRICTION_C620_RIGHT_SIGN * dps);
}

/* 刷新观测镜像（EP 可看）：机械 deg/s、电流计数、速度环输出 */
static void FrictionC620UpdateDebug(void)
{
    if (friction_l != NULL)
    {
        dbg_fric_l_speed = friction_l->measure.speed_aps;
        dbg_fric_l_ref = friction_target_dps[0];
        dbg_fric_l_cur = (float)friction_l->measure.real_current;
        dbg_fric_l_out = friction_l->motor_controller.speed_PID.Output;
    }
    if (friction_r != NULL)
    {
        dbg_fric_r_speed = friction_r->measure.speed_aps;
        dbg_fric_r_ref = friction_target_dps[1];
        dbg_fric_r_cur = (float)friction_r->measure.real_current;
        dbg_fric_r_out = friction_r->motor_controller.speed_PID.Output;
    }
}

void FrictionC620Task(void)
{
#if FRICTION_C620_TEST_SEQ
    /* 台架自动序列（跑一次）：上电 5 s 后依次追第 1/2/3 档，每档 5 s，之后自动停止 */
    static uint32_t seq_t0 = 0;
    static uint8_t seq_started = 0, seq_done = 0;
    if (!seq_started)
    {
        seq_t0 = (uint32_t)DWT_GetTimeline_ms();
        seq_started = 1;
    }
    if (!seq_done)
    {
        const uint32_t el = (uint32_t)DWT_GetTimeline_ms() - seq_t0;
        if (el < 5000)
            FrictionC620Stop();
        else if (el < 10000)
        {
            FrictionC620Enable();
            FrictionC620SetTargetDps(FRICTION_SPEED_REF_15);
        }
        else if (el < 15000)
        {
            FrictionC620Enable();
            FrictionC620SetTargetDps(FRICTION_SPEED_REF_18);
        }
        else if (el < 20000)
        {
            FrictionC620Enable();
            FrictionC620SetTargetDps(FRICTION_SPEED_REF_30);
        }
        else
        {
            FrictionC620Stop();
            seq_done = 1;
        }
    }
#elif FRICTION_C620_TEST_DPS != 0
    /* 台架无遥控直通测试：忽略 shoot_cmd，直接使能并输出固定目标机械角速度（deg/s） */
    FrictionC620Enable();
    FrictionC620SetTargetDps((float)FRICTION_C620_TEST_DPS);
#else
    static float dps;
    /* 未收到新消息时 shoot_cmd_recv 保留上一帧（SubGetMessage 无数据不写） */
    SubGetMessage(shoot_sub, &shoot_cmd_recv);

    /* 同 Omni：shoot_mode=SHOOT_OFF 急停，否则使能 */
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
        FrictionC620Stop();
    else
        FrictionC620Enable();

    if (shoot_cmd_recv.friction_mode == FRICTION_ON)
    {
        /* 同 Omni：按弹速档位选目标转速（电机轴机械 deg/s） */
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
        FrictionC620SetTargetDps(dps);
    }
    else /* 关闭摩擦轮：目标恒为 0 */
    {
        FrictionC620SetTargetDps(0.0f);
        dbg_fric_speed_ovr_applied = 0.0f;
    }
#endif

    FrictionC620UpdateDebug();
    if (shoot_pub != NULL)
        PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
}
