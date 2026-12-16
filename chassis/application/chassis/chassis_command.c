#include "chassis_command.h"
#ifdef CHASSIS_BOARD
#include "can_comm.h"
#include <string.h>

_Static_assert(sizeof(Chassis_Ctrl_Cmd_s) <= CAN_COMM_MAX_BUFFSIZE, "CANComm command too large");
static CANCommInstance *chassis_cmd_can;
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
        first = !received;
        received = 1;
    }
    __set_PRIMASK(mask);

    /* LINK_LOST 直接置 STOPPED 并进入六电机零力门，不收腿、不触发翻身确认。 */
    if (!received)
        *cmd = (Chassis_Ctrl_Cmd_s){.chassis_mode = CHASSIS_NO_FOLLOW,
                                   .park_command = CHASSIS_PARK_LINK_LOST,
                                   .jump_command = CHASSIS_JUMP_CANCEL};
    return first;
}
#endif
