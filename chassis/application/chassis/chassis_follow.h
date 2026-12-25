#pragma once
#include <stdint.h>

// 未实车整定。允许移动的朝向误差 10°，判定已经到位的误差 2°。
#define FOLLOW_MOVE_RAD 0.1745329252f
#define FOLLOW_ALIGNED_RAD 0.034906585f
#define FOLLOW_MAX_WZ 4.f // 跟随/键鼠转向目标角速度上限 2→4 rad/s（2026-12-25 用户确认）
#define FOLLOW_DEADZONE_RAD 0.1745329252f // 无按键跟随云台相对角死区 ±10°（2026-12-25 用户确认）

typedef struct {
    int8_t forward, left, direction;
    float offset;   // 机头相对枪口的目标偏角，左正 rad
    uint8_t aligned;
} ChassisFollow;

// 输入云台坐标系速度和编码器偏角（云台减车头）。返回角误差，输出纵向速度 m/s。
float ChassisFollowStep(ChassisFollow *state, float forward, float left, float relative, float *speed);
// 与既有航向积分配合，扣除已给出但车体尚未跟上的目标角。
float ChassisFollowTurn(float error, float target_lead, float dt);
