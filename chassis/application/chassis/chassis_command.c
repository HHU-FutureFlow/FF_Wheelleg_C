#include "chassis_command.h"
#ifdef CHASSIS_BOARD
#include "can_comm.h"
#if WHEELLEG_REMOTE_MODE == WHEELLEG_REMOTE_DBUS
#include "robot_keyboard.h"
static uint8_t mouse_ticks;
#endif
#include <string.h>

_Static_assert(sizeof(Chassis_Ctrl_Cmd_s) <= CAN_COMM_MAX_BUFFSIZE, "CANComm command too large");
static CANCommInstance *chassis_cmd_can;
static volatile float yaw_rate;
static volatile uint8_t yaw_permitted;
static volatile uint8_t yaw_park;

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
    // 鼠标位移只覆盖一个 200 Hz 指令周期，漏包时不重复转到守护超时。
    if (received && cmd->chassis_mode == CHASSIS_FOLLOW_GIMBAL_YAW)
    {
        if (fresh) mouse_ticks = 5;
        mouse_rate = mouse_ticks ? RobotKeyboardYaw(cmd->keyboard.mouse_x) : 0.f;
        if (mouse_ticks) --mouse_ticks;
    }
    else
        mouse_ticks = 0;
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
    __set_PRIMASK(saved);
    return first;
}
#endif
