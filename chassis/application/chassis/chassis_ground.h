#pragma once
#include "../debug_mode/recovery_path.h"

#define REC_TORQUE_LIMIT 30.0f // N·m，仅贴地收腿与反向释放
extern RecoveryLeg rec_actual[2]; // 左右世界系观测，正式与台架共用
// 使用本拍 GasSpring_Estimate 结果，不重复估计。返回 0 时调用者撤力。
int GroundJointCommands(const RecoveryRef old[2], int reanchor, float command[4]);
// 正式版每拍填入实际位形，返回 1 继续，0 释放完成，-1 反馈或解算异常。
int GroundMotion(RecoveryState phase, int start, uint32_t now, float vl, float vr, float command[4]);
