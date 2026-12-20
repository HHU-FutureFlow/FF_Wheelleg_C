#pragma once
#include "robot_def.h"

#ifdef CHASSIS_BOARD
void ChassisCommandInit(void);
uint8_t ChassisYawCommand(float *rate);
/* 每拍更新底盘快照。首包或断联恢复时返回 1，调用方同步一次性事件基线。 */
uint8_t ChassisCommandReceive(Chassis_Ctrl_Cmd_s *cmd);
#endif
