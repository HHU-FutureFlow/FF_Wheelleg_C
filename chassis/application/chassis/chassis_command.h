#pragma once
#include "robot_def.h"

#ifdef CHASSIS_BOARD
void ChassisCommandInit(void);
// 同一拍的速度、明确停放请求和使能许可。无帧撤力，但不产生回正事件。
uint8_t ChassisYawCommand(float *rate, uint8_t *park);
/* 每拍更新底盘快照。首包或断联恢复时返回 1，调用方同步一次性事件基线。 */
uint8_t ChassisCommandReceive(Chassis_Ctrl_Cmd_s *cmd);
#endif
