#pragma once
#include "robot_def.h"

#ifdef CHASSIS_BOARD
void ChassisCommandInit(void);
// 读取一次回正按键上升沿（消费型）。当前键掩码默认 0 未绑定实体键，先用 EP yaw_home_trigger。
uint8_t ChassisYawHomeKeyEdge(void);
// 同一拍的速度、明确停放请求和使能许可。无帧撤力，但不产生回正事件。
uint8_t ChassisYawCommand(float *rate, uint8_t *park);
// 正式 DBUS 鼠标 Yaw 余量池步长（仅 WHEELLEG_REMOTE_MODE==DBUS 且非 GIMBAL_BENCH 定义）：2 ms Yaw 环调用。
float ChassisYawMouseStep(float dt, uint8_t run, uint8_t *active);
/* 每拍更新底盘快照。首包或断联恢复时返回 1，调用方同步一次性事件基线。 */
uint8_t ChassisCommandReceive(Chassis_Ctrl_Cmd_s *cmd);
#endif
