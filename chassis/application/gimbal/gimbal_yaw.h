#pragma once
#include <stdint.h>
#include "dmmotor.h"
extern volatile DM_Motor_Measure_s yaw_motor_feedback;
extern volatile float yaw_zero_angle;
extern volatile int8_t yaw_sign;
extern volatile float yaw_limit_min;
extern volatile float yaw_limit_max;
extern volatile float yaw_angle_kp;
extern volatile float yaw_angle_ki;
extern volatile float yaw_angle_kd;
extern volatile float yaw_speed_kp;
extern volatile float yaw_speed_ki;
extern volatile float yaw_speed_kd;
extern volatile float yaw_speed_max;
extern volatile float yaw_torque_max;
extern volatile float yaw_target_angle;
extern volatile float yaw_speed_ref;
extern volatile float yaw_torque;

// CAN1 ID 6，角度 rad，速度 rad/s，力矩 N·m。初始化一次，之后每 2 ms 调用。
void GimbalYawInit(void);
void GimbalYawControl(void);
