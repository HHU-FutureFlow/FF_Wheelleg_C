/**
 * @file robot_def.h
 * @author NeoZeng neozng1@hnu.edu.cn
 * @author Even
 * @version 0.1
 * @date 2022-12-02
 *
 * @copyright Copyright (c) HNU YueLu EC 2022 all rights reserved
 *
 */
#pragma once // 可以用#pragma once代替#ifndef ROBOT_DEF_H(header guard)
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "ins_task.h"
#include "master_process.h"
#include "stdint.h"

#define CHASSIS_USE_N630_VESC 0 //1为底盘用N630
#define CHASSIS_TYPE 0 //0为全向轮底盘，1为麦克纳姆轮底盘

/* ===== 轮腿遥控接入模式(编译期切换,改后需重编译) =====
 * WHEELLEG_REMOTE_NONE: 不接遥控,纯站立调试。robot_cmd 每拍发布
 *   CHASSIS_STANDING_TEST,chassis 按原始硬编码基线跑(全零目标+腿长0.25m(rec_l_rise))。
 * WHEELLEG_REMOTE_SBUS: FS-i6X + iA6B (SW3两档=行驶使能, SW2三档=腿长挡, SW0运行中上拨停放、见过上挡后下挡使能)。
 * WHEELLEG_REMOTE_DBUS: DT7，右上停放、中/下使能，左上保持、中遥控、下键鼠。
 * WHEELLEG_REMOTE_VT02: 仅 USART1 接收图传或串口桥的 0x0304 键鼠帧。 */
#define WHEELLEG_REMOTE_NONE 0
#define WHEELLEG_REMOTE_SBUS 1
#define WHEELLEG_REMOTE_DBUS 2
#define WHEELLEG_REMOTE_VT02 3
/* 正式构建默认 DT7/DBUS。接 iA6B 时用 -DWHEELLEG_REMOTE_MODE=WHEELLEG_REMOTE_SBUS 覆盖两板。 */
#ifndef WHEELLEG_REMOTE_MODE
#define WHEELLEG_REMOTE_MODE WHEELLEG_REMOTE_DBUS
#endif
#define WHEELLEG_VT02_FALLBACK 1 /* SBUS/DBUS 离线时允许 VT‑02 接管，设为 0 可关闭 */

/* CMake 的台架构建注入 1；默认入口使用普通固件。 */
#define BENCH_TARGET_NONE 0
#define BENCH_TARGET_CHASSIS 1
#define BENCH_TARGET_GIMBAL 2
#ifndef WHEELLEG_BENCH_TARGET
#define WHEELLEG_BENCH_TARGET BENCH_TARGET_NONE
#endif
#define GIMBAL_BENCH (WHEELLEG_DEBUG_MODE && WHEELLEG_BENCH_TARGET == BENCH_TARGET_GIMBAL)

#ifndef WHEELLEG_DEBUG_MODE
#define WHEELLEG_DEBUG_MODE 0
#endif

/* 首次整合用现有底盘做基线构建，跳跃和两组常态试验分别在编译时开启。
 * 【2026-12-09】默认改回 0，与同事版 Wheelleg-main 对齐：跳跃模块会让
 * ChassisJump_Update 常驻并改写 feedback.wheel_theta_scale / hip_pitch_scale，
 * 排除它对本轮平衡/起立调试的干扰。做跳跃时再单独置 1。 */
#ifndef WHEELLEG_JUMP_ENABLE
#define WHEELLEG_JUMP_ENABLE 0
#endif
#ifndef WHEELLEG_BALANCE_POSITION_HOLD
#define WHEELLEG_BALANCE_POSITION_HOLD 0
#endif
#ifndef WHEELLEG_BALANCE_LEG_VEL_HOLD
#define WHEELLEG_BALANCE_LEG_VEL_HOLD 0
#endif

#define WHEELLEG_REMOTE_HAS_RC (WHEELLEG_REMOTE_MODE == WHEELLEG_REMOTE_SBUS || \
                                WHEELLEG_REMOTE_MODE == WHEELLEG_REMOTE_DBUS)
#define WHEELLEG_REMOTE_HAS_VT02 (WHEELLEG_REMOTE_MODE == WHEELLEG_REMOTE_VT02 || \
                                  (WHEELLEG_REMOTE_HAS_RC && WHEELLEG_VT02_FALLBACK))

/* 解析层开关由上面的模式派生,勿单独修改 */
#if WHEELLEG_REMOTE_MODE == WHEELLEG_REMOTE_DBUS
#define REMOTE_CONTROL_USE_SBUS 0
#else
#define REMOTE_CONTROL_USE_SBUS 1
#endif

/* 开发板类型定义,烧录时注意不要弄错对应功能;修改定义后需要重新编译,只能存在一个定义! */
// #define ONE_BOARD // 单板控制整车
// #define CHASSIS_BOARD //底盘板
#define GIMBAL_BOARD  //云台板

#define VISION_USE_VCP  // 使用虚拟串口发送视觉数据
// #define VISION_USE_UART // 使用串口发送视觉数据

/* 机器人重要参数定义,注意根据不同机器人进行修改,浮点数需要以.0或f结尾,无符号以u结尾 */
// 云台参数
#define YAW_CHASSIS_ALIGN_ECD 6730  // 云台和底盘对齐指向相同方向时的电机编码器值,若对云台有机械改动需要修改
#define YAW_ECD_GREATER_THAN_4096 0 // ALIGN_ECD值是否大于4096,是为1,否为0;用于计算云台偏转角度
#define PITCH_HORIZON_ECD 3412      // 云台处于水平位置时编码器值,若对云台有机械改动需要修改
#define PITCH_MAX_ANGLE 0           // 云台竖直方向最大角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)
#define PITCH_MIN_ANGLE 0           // 云台竖直方向最小角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)
// 发射参数
#define ONE_BULLET_DELTA_ANGLE 36    // 发射一发弹丸拨盘转动的距离,由机械设计图纸给出
#define REDUCTION_RATIO_LOADER 19.0f // 2006拨盘电机的减速比,英雄需要修改为3508的19.0f
#define NUM_PER_CIRCLE 10            // 拨盘一圈的装载量

/* ===== 摩擦轮 C620 电调（云台板 application/shoot/friction_c620.c，CAN1，DJI 标准帧，C620 ID 左1/右4） =====
 * FRICTION_C620_ENABLE: 1=启用（RobotInit 注册 M3508 实例、RobotTask 跑 FrictionC620Task）
 * 目标转速为电机轴机械 deg/s（沿用 Omni-main 云台数值），按弹速档位选择 */
#ifndef FRICTION_C620_ENABLE
#define FRICTION_C620_ENABLE 1
#endif
#define FRICTION_SPEED_REF_15 5000.0f  // 15 m/s 档，电机轴 deg/s
#define FRICTION_SPEED_REF_18 20000.0f // 18 m/s 档
#define FRICTION_SPEED_REF_30 46000.0f // 30 m/s 档（未接裁判系统弹速时默认档）
/* 单电调台架（当前只有一块 C620）：要创建的 C620 ID：0=左右都建(左1/右4)，1=只建左(ID1)，2=只建右(ID4) */
#ifndef FRICTION_C620_SINGLE_ID
#define FRICTION_C620_SINGLE_ID 0
#endif
/* 台架自动序列：置 1 时上电 5 s 后依次追第 1/2/3 档（FRICTION_SPEED_REF_15/18/30），每档 5 s 随后自动停止。
 * 仅台架用，正式固件必须为 0（否则每次上电飞转） */
#ifndef FRICTION_C620_TEST_SEQ
#define FRICTION_C620_TEST_SEQ 0
#endif
/* 台架无遥控直通测试：非 0 时 FrictionC620Task 忽略 shoot_cmd，直接使能并输出该目标机械角速度（deg/s，= rpm×6）。
 * 例：5000 = 833 rpm（第 1 档）；46000 = 7667 rpm（第 3 档，M3508 24V 空载约 54000）。正式联遥控后改回 0。 */
#ifndef FRICTION_C620_TEST_DPS
#define FRICTION_C620_TEST_DPS 0
#endif

/* ===== 摩擦轮 N630 电调（VESC 版，云台板 application/shoot/shoot_friction.c，CAN1，VESC ID 左1/右2） =====
 * 与 C620 版二选一：两者同一套 dbg_fric_* / shoot_cmd 接口，不能同时打开 */
#ifndef SHOOT_FRICTION_ENABLE
#define SHOOT_FRICTION_ENABLE 0
#endif
/* 单电调台架（当前只有一块 N630 电调）：要创建的 VESC ID：0=左右都建(1/2)，1=只建左(ID1)，2=只建右(ID2) */
#ifndef SHOOT_FRICTION_SINGLE_ID
#define SHOOT_FRICTION_SINGLE_ID 1
#endif
/* 台架无遥控直通测试：非 0 时 ShootFrictionTask 忽略 shoot_cmd，直接使能并输出该目标电转速（ERPM=机械RPM×7）。
 * 7000 ERPM = 机械 1000 rpm；正式联遥控后改回 0。 */
#ifndef SHOOT_FRICTION_TEST_ERPM
#define SHOOT_FRICTION_TEST_ERPM 7000
#endif
// 机器人底盘修改的参数,单位为mm(毫米)
#define WHEEL_BASE 350              // 纵向轴距(前进后退方向)
#define TRACK_WIDTH 300             // 横向轮距(左右平移方向)
#define CENTER_GIMBAL_OFFSET_X 0    // 云台旋转中心距底盘几何中心的距离,前后方向,云台位于正中心时默认设为0
#define CENTER_GIMBAL_OFFSET_Y 0    // 云台旋转中心距底盘几何中心的距离,左右方向,云台位于正中心时默认设为0
#define RADIUS_WHEEL 60             // 轮子半径
#define REDUCTION_RATIO_WHEEL 14.0f // 电机减速比,因为编码器量测的是转子的速度而不是输出轴的速度故需进行转换
#define WHEEL_DIST_TO_CENTER  180

#define KEYBOARD_CHASSIS_BASE_SPEED 500.0f
#define KEYBOARD_SHIFT_SPEED_SCALE 1.6f




#define GYRO2GIMBAL_DIR_YAW -1 // 陀螺仪数据相较于云台的yaw的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_PITCH 1 // 陀螺仪数据相较于云台的pitch的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_ROLL 1  // 陀螺仪数据相较于云台的roll的方向,1为相同,-1为相反

// 检查是否出现主控板定义冲突,只允许一个开发板定义存在,否则编译会自动报错
#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || \
    (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) ||  \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error Conflict board definition! You can only define one board type.
#endif










#pragma pack(1) // 压缩结构体,取消字节对齐,下面的数据都可能被传输
/* -------------------------基本控制模式和数据类型定义-------------------------*/
/**
 * @brief 这些枚举类型和结构体会作为CMD控制数据和各应用的反馈数据的一部分
 *
 */
// 机器人状态
typedef enum
{
    ROBOT_STOP = 0,
    ROBOT_READY,
} Robot_Status_e;

// 应用状态
typedef enum
{
    APP_OFFLINE = 0,
    APP_ONLINE,
    APP_ERROR,
} App_Status_e;

// 底盘模式设置
/**
 * @brief 后续考虑修改为云台跟随底盘,而不是让底盘去追云台,云台的惯量比底盘小.
 *
 */
typedef enum
{
    CHASSIS_ZERO_FORCE = 0,    // 电流零输入
    CHASSIS_ROTATE,            // 小陀螺模式
    CHASSIS_NO_FOLLOW,         // 不跟随，允许全向平移
    CHASSIS_FOLLOW_GIMBAL_YAW, // 跟随模式，底盘叠加角度环控制
    CHASSIS_WHEELLEG_DRIVE,    // 轮腿遥控行驶: vx=前后速度指令(m/s), wz=转向角速度指令(rad/s)
    CHASSIS_STANDING_TEST,     // 轮腿站立调试: 全零目标+腿长0.25m(rec_l_rise),与未接遥控的硬编码基线一致
    CHASSIS_DT7_STICK,        // DBUS 左杆原始通道，底盘板解算
} chassis_mode_e;

// 云台模式设置
typedef enum
{
    GIMBAL_ZERO_FORCE = 0, // 电流零输入
    GIMBAL_FREE_MODE,      // 云台自由运动模式,即与底盘分离(底盘此时应为NO_FOLLOW)反馈值为电机total_angle;似乎可以改为全部用IMU数据?
    GIMBAL_GYRO_MODE,      // 云台陀螺仪反馈模式,反馈值为陀螺仪pitch,total_yaw_angle,底盘可以为小陀螺和跟随模式
} gimbal_mode_e;

// 发射模式设置
typedef enum
{
    SHOOT_OFF = 0,
    SHOOT_ON,
} shoot_mode_e;
typedef enum
{
    FRICTION_OFF = 0, // 摩擦轮关闭
    FRICTION_ON,      // 摩擦轮开启
} friction_mode_e;

typedef enum
{
    LID_OPEN = 0, // 弹舱盖打开
    LID_CLOSE,    // 弹舱盖关闭
} lid_mode_e;

typedef enum
{
    LOAD_STOP = 0,  // 停止发射
    LOAD_REVERSE,   // 反转
    LOAD_1_BULLET,  // 单发
    LOAD_3_BULLET,  // 三发
    LOAD_BURSTFIRE, // 连发
} loader_mode_e;

// 功率限制,从裁判系统获取,是否有必要保留?
typedef struct
{ // 功率控制
    float chassis_power_mx;
} Chassis_Power_Data_s;

/* ----------------CMD应用发布的控制数据,应当由gimbal/chassis/shoot订阅---------------- */
/**
 * @brief 对于双板情况,遥控器和pc在云台,裁判系统在底盘
 *
 */
/* 零值用于没有跳跃控制源的消息。掉线不能当成操作者松杆。 */
typedef enum
{
    CHASSIS_JUMP_CANCEL = 0,
    CHASSIS_JUMP_RELEASED,
    CHASSIS_JUMP_HELD,
} chassis_jump_cmd_e;

typedef enum
{
    CHASSIS_PARK_RUN = 0,
    CHASSIS_PARK_REQUEST,
    CHASSIS_PARK_LINK_LOST
} chassis_park_cmd_e;

typedef enum
{
    CHASSIS_RC_FORWARD_INACTIVE = 0,
    CHASSIS_RC_FORWARD_DEFLECTED,
    CHASSIS_RC_FORWARD_CENTERED,
} chassis_rc_forward_e;

// cmd发布的底盘控制数据,由chassis订阅
typedef struct
{
    // 控制部分
    float vx;           // 前进方向速度
    float vy;           // 横移方向速度
    float wz;           // 旋转速度
    float offset_angle; // 底盘和归中位置的夹角
    chassis_mode_e chassis_mode;
    // 仅在对应模式解释，复用原 4 字节槽，保留 REC1 台架标识和 38 字节布局。
    union {
        int chassis_speed_buff;
        struct { uint16_t keys; int16_t mouse_x; } keyboard;
        struct { int16_t forward, turn; } stick;
    };
    float leg_length_target; // 行驶腿长目标 m(2026-11-15 SW2三挡: 0.15/0.25/0.35; 0=不使用→chassis恒 rec_l_rise, 态1~4/6/7 恢复流程不接)
    // UI部分
    //  ...
    uint32_t step_window_request; /* SBUS SW1 有效上→下时递增，底盘消费一次 */
    uint8_t jump_command;        /* chassis_jump_cmd_e，SBUS 跳跃按住、松杆或取消 */
    uint8_t park_command;        /* chassis_park_cmd_e，SWA 可控停放请求及 SBUS 掉线锁存 */
    int8_t spin_command;         /* 小陀螺: 0=关, +1=左转陀螺, -1=右转陀螺(当前 SBUS 未映射) */
    uint8_t rc_forward;           /* chassis_rc_forward_e，纵向摇杆过低通前的状态 */

    float yaw_speed_ref; // 左正，rad/s
    uint8_t yaw_enable;   // 遥控在线且 SW0 已解锁
} Chassis_Ctrl_Cmd_s;
#if defined(CHASSIS_BOARD) || defined(GIMBAL_BOARD)
_Static_assert(sizeof(Chassis_Ctrl_Cmd_s) == 38, "Chassis CAN protocol mismatch");
#endif

// cmd发布的云台控制数据,由gimbal订阅
typedef struct
{ // 云台角度控制
    float yaw;
    float pitch;
    float chassis_rotate_wz;

    gimbal_mode_e gimbal_mode;
} Gimbal_Ctrl_Cmd_s;

// cmd发布的发射控制数据,由shoot订阅
typedef struct
{
    shoot_mode_e shoot_mode;
    loader_mode_e load_mode;
    lid_mode_e lid_mode;
    friction_mode_e friction_mode;
    Bullet_Speed_e bullet_speed; // 弹速枚举
    uint8_t rest_heat;
    float shoot_rate; // 连续发射的射频,unit per s,发/秒
} Shoot_Ctrl_Cmd_s;

typedef struct
{
    float yaw_ref;
    float yaw_angle;
    float yaw_gyro;
    uint8_t enable;
    uint8_t mode;
} Yaw_Ctrl_Cmd_s;



/* ----------------gimbal/shoot/chassis发布的反馈数据----------------*/
/**
 * @brief 由cmd订阅,其他应用也可以根据需要获取.
 *
 */

typedef struct
{
#if defined(CHASSIS_BOARD) || defined(GIMBAL_BOARD) // 非单板的时候底盘还将imu数据回传(若有必要)
    // attitude_t chassis_imu_data;
#endif
    // 后续增加底盘的真实速度
    // float real_vx;
    // float real_vy;
    // float real_wz;

    uint8_t rest_heat;           // 剩余枪口热量
    Bullet_Speed_e bullet_speed; // 弹速限制
    Enemy_Color_e enemy_color;   // 0 for blue, 1 for red

} Chassis_Upload_Data_s;


typedef struct
{
    attitude_t gimbal_imu_data;
    uint16_t yaw_motor_single_round_angle;
} Gimbal_Upload_Data_s;

typedef struct
{
    float loader_angle;
    float loader_speed;
    float loader_current;
    
} Shoot_Upload_Data_s;

typedef struct
{
    uint16_t yaw_motor_single_round_angle;
    float yaw_angle;
    float yaw_speed;
    uint8_t online;
} Yaw_Upload_Data_s;


#pragma pack() // 开启字节对齐,结束前面的#pragma pack(1)

#endif // !ROBOT_DEF_H
