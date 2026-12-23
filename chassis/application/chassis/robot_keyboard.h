#pragma once
#include "robot_def.h"
#include "chassis_follow.h"

// 首版速度 m/s、腿长 m；上电中档，C/Z 分别按中→高→低循环。
#define DT7_SPEED_GEARS {0.5f, 1.f, 1.5f}
#define DT7_LEG_GEARS {0.15f, 0.25f, 0.35f}
#define DT7_BOOST 1.5f

#define DT7_YAW_RATE_PER_COUNT 0.04f  // rad/s，单个 5 ms 指令周期，待实测
#define DT7_STICK_VX 1.5f
#define DT7_STICK_WZ 2.f

typedef struct {
    ChassisFollow follow;
    uint16_t previous;
    uint8_t active, spin, speed_gear, leg_gear;
} RobotKeyboard;

#define ROBOT_KEYBOARD_INIT {.speed_gear = 1, .leg_gear = 1}

// 在底盘板 1 kHz 控制周期中处理命令副本，输出纵向速度和转速。lead 为已积分的航向目标减实测值，rad。
void RobotKeyboardUpdate(RobotKeyboard *s, Chassis_Ctrl_Cmd_s *cmd,
                         float relative, uint8_t valid, float lead, float dt);
float RobotKeyboardYaw(int16_t mouse_x);
