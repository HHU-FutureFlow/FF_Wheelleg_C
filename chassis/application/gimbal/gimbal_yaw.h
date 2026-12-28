#pragma once
#include <stdint.h>
#include "yaw_params.h"
#include "dmmotor.h"
#include "yaw_position.h"
extern volatile DM_Motor_Measure_s yaw_motor_feedback;
extern YAW_PARAM float yaw_zero_angle;
extern YAW_PARAM int8_t yaw_sign;
extern YAW_PARAM float yaw_angle_kp;
extern YAW_PARAM float yaw_angle_ki;
extern YAW_PARAM float yaw_angle_kd;
extern YAW_PARAM float yaw_speed_kp;
extern YAW_PARAM float yaw_speed_ki;
extern YAW_PARAM float yaw_speed_kd;
extern YAW_PARAM float yaw_speed_max;
extern YAW_PARAM float yaw_torque_max;
extern volatile float yaw_target_angle;
extern volatile float yaw_speed_ref;
extern volatile float yaw_torque;
extern volatile uint8_t yaw_ctrl_use_eso_lqr; // 0=新架构控制律（默认），1=ESO-LQR 控制律

// CAN1 ID 6，角度 rad，速度 rad/s，力矩 N·m。初始化一次，之后每 2 ms 调用。
void GimbalYawInit(void);
void GimbalYawControl(void);
