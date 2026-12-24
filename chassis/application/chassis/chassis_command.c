#include "chassis_command.h"
#ifdef CHASSIS_BOARD
#include "can_comm.h"
#if WHEELLEG_REMOTE_MODE == WHEELLEG_REMOTE_DBUS
#include "robot_keyboard.h"
#include <math.h>
#if GIMBAL_BENCH
static uint8_t mouse_ticks;
#else
// 2026-12-25 移植台架定稿 Yaw 鼠标余量池参数；输入为云台经 0x312 yaw_speed_ref 字段传来的本次激活累计目标角。
#define FORMAL_YAW_MOUSE_MAX_RATE 6.0f
#define FORMAL_YAW_MOUSE_TAU_S    0.012f
#define FORMAL_YAW_MOUSE_REM_MAX  1.0f
#define FORMAL_YAW_MOUSE_TIMEOUT_MS 50u

static volatile uint8_t formal_yaw_mouse_link;
static volatile float formal_yaw_mouse_acc;
static volatile uint32_t formal_yaw_mouse_ms;
static float formal_yaw_consumed, formal_yaw_rem;
static uint8_t formal_yaw_prev_on;

float ChassisYawMouseStep(float dt, uint8_t run, uint8_t *active)
{
    const uint32_t mask0 = __get_PRIMASK();
    __disable_irq();
    const uint8_t link = formal_yaw_mouse_link;
    const float acc = formal_yaw_mouse_acc;
    const uint32_t rx_ms = formal_yaw_mouse_ms;
    __set_PRIMASK(mask0);
    const uint8_t on = run && link && (HAL_GetTick() - rx_ms < FORMAL_YAW_MOUSE_TIMEOUT_MS);
    if (active)
        *active = on;

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    float rem = formal_yaw_rem;
    float step = 0.f;
    if (!on || !(dt > 0.f))
    {
        rem = 0.f;
        formal_yaw_consumed = acc;
        formal_yaw_prev_on = 0u;
    }
    else
    {
        // 累计角差分入账：重复帧不重复积分、丢包由下一包累计差补齐、重入首拍对齐基准不清算旧账。
        const float delta = formal_yaw_prev_on ? (acc - formal_yaw_consumed) : 0.f;
        formal_yaw_consumed = acc;
        formal_yaw_prev_on = 1u;
        rem += isfinite(delta) ? delta : 0.f;
        if (!isfinite(rem))
            rem = 0.f;
        rem = fminf(FORMAL_YAW_MOUSE_REM_MAX, fmaxf(-FORMAL_YAW_MOUSE_REM_MAX, rem));
        const float rate = fminf(FORMAL_YAW_MOUSE_MAX_RATE,
                                 fmaxf(-FORMAL_YAW_MOUSE_MAX_RATE, rem / fmaxf(0.001f, FORMAL_YAW_MOUSE_TAU_S)));
        step = rate * dt;
        rem -= step;
    }
    formal_yaw_rem = rem;
    __set_PRIMASK(mask);
    return isfinite(step) ? step : 0.f;
}
#endif
#endif
#include <string.h>

_Static_assert(sizeof(Chassis_Ctrl_Cmd_s) <= CAN_COMM_MAX_BUFFSIZE, "CANComm command too large");
static CANCommInstance *chassis_cmd_can;
static volatile float yaw_rate;
static volatile uint8_t yaw_permitted;
static volatile uint8_t yaw_park;
static volatile uint8_t home_key_edge;
static uint16_t prev_home_keys;
// DBUS 18B 帧的 16 位键掩码仅含 W/S/A/D/Shift/Ctrl/Q/E/R/F/G/Z/X/C/V/B，不含 J 键。
// 用户指定 J 暂无法经 DBUS 接收，实体键掩码暂留 0；确认 Q/E/F/V 等键后改此处即可，EP 触发独立可用。
#define CHASSIS_HOME_KEY_MASK 0u

// 仅接收任务消费 CANComm 快照，独立控制任务读取本地副本。
uint8_t ChassisYawCommand(float *rate, uint8_t *park)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *rate = yaw_rate;
    *park = yaw_park;
    uint8_t allowed = yaw_permitted && CANCommIsOnline(chassis_cmd_can);
    __set_PRIMASK(mask);
    return allowed;
}
static uint8_t received;

void ChassisCommandInit(void)
{
    CANComm_Init_Config_s config = {
        .can_config = {.can_handle = &hcan1, .tx_id = 0x311, .rx_id = 0x312},
        .recv_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .send_data_len = sizeof(Chassis_Upload_Data_s),
        .daemon_count = 10, /* 约 100 ms，只有完整且 CRC 正确的指令刷新计数。 */
    };
    chassis_cmd_can = CANCommInit(&config);
    received = 0;
}

uint8_t ChassisCommandReceive(Chassis_Ctrl_Cmd_s *cmd)
{
    uint8_t first = 0;
#if WHEELLEG_REMOTE_MODE == WHEELLEG_REMOTE_DBUS
    uint8_t fresh = 0;
#endif
    /* 只保护快照，避免中断覆盖半份指令。守护计数在首包前也可能非零。 */
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (!CANCommIsOnline(chassis_cmd_can))
    {
        received = 0;
        chassis_cmd_can->update_flag = 0;
    }
    else if (chassis_cmd_can->update_flag)
    {
        memcpy(cmd, CANCommGet(chassis_cmd_can), sizeof(*cmd));
#if WHEELLEG_REMOTE_MODE == WHEELLEG_REMOTE_DBUS
        fresh = 1;
#endif
        first = !received;
        received = 1;
    }
    __set_PRIMASK(mask);

#if RECOVERY_BENCH
    // 区分底盘收不到帧和云台板收到遥控失联，供唯一 DAP 入口观察。
    extern volatile uint8_t rec_can_online;
    rec_can_online = received;
#endif
    /* LINK_LOST 直接置 STOPPED 并进入六电机零力门，不收腿、不触发翻身确认。 */
    if (!received)
        *cmd = (Chassis_Ctrl_Cmd_s){.chassis_mode = CHASSIS_NO_FOLLOW,
                                   .park_command = CHASSIS_PARK_LINK_LOST,
                                   .jump_command = CHASSIS_JUMP_CANCEL};
#if WHEELLEG_REMOTE_MODE == WHEELLEG_REMOTE_DBUS
    float mouse_rate = 0;
#if GIMBAL_BENCH
    // 台架旧鼠标路径仅在台架分支保留（正式由余量池步长替代）。
    if (received && cmd->chassis_mode == CHASSIS_FOLLOW_GIMBAL_YAW)
    {
        if (fresh) mouse_ticks = 5;
        mouse_rate = mouse_ticks ? RobotKeyboardYaw(cmd->keyboard.mouse_x) : 0.f;
        if (mouse_ticks) --mouse_ticks;
    }
    else
        mouse_ticks = 0;
#else
    // 正式键鼠模式：yaw_rate 置 0 让原许可/接口有效，实际角度增量由 ChassisYawMouseStep 余量池给出。
    const uint8_t mlink = received && cmd->chassis_mode == CHASSIS_FOLLOW_GIMBAL_YAW &&
                          cmd->yaw_enable == 1u && cmd->park_command == CHASSIS_PARK_RUN;
    formal_yaw_mouse_link = mlink;
    formal_yaw_mouse_acc = mlink ? cmd->yaw_speed_ref : 0.f;
    if (mlink && fresh)
        formal_yaw_mouse_ms = HAL_GetTick();
#endif
#endif
    const uint32_t saved = __get_PRIMASK();
    __disable_irq();
    // 只有明确的停放帧才重新安排回正。CAN 超时后从当前姿态恢复。
    yaw_park = received && cmd->park_command == CHASSIS_PARK_REQUEST;
#if WHEELLEG_REMOTE_MODE == WHEELLEG_REMOTE_DBUS
    yaw_rate = cmd->chassis_mode == CHASSIS_FOLLOW_GIMBAL_YAW ? mouse_rate : cmd->yaw_speed_ref;
#else
    yaw_rate = cmd->yaw_speed_ref;
#endif
    yaw_permitted = received && cmd->yaw_enable == 1u && yaw_rate >= -1 && yaw_rate <= 1;
    const uint16_t home_keys = received ? cmd->keyboard.keys : 0u;
    if ((home_keys & CHASSIS_HOME_KEY_MASK) && !(prev_home_keys & CHASSIS_HOME_KEY_MASK))
        home_key_edge = 1u;
    prev_home_keys = home_keys;
    __set_PRIMASK(saved);
    return first;
}

uint8_t ChassisYawHomeKeyEdge(void)
{
    uint8_t edge;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    edge = home_key_edge;
    home_key_edge = 0u;
    __set_PRIMASK(mask);
    return edge;
}
#endif
