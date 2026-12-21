#pragma once
#include <stdint.h>
// 台架补偿全部开启，力矩和增益初值为零。单位与符号见手动调参手册。
extern volatile uint8_t yaw_ff_enable;
extern volatile uint8_t yaw_ff_accel_enable;
extern volatile float yaw_ff_g_sin;
extern volatile float yaw_ff_g_cos;
extern volatile float yaw_ff_friction;
extern volatile float yaw_ff_friction_hi;
extern volatile float yaw_ff_friction_lo;
extern volatile float yaw_ff_friction_b;
extern volatile float yaw_ff_kick_torque;
extern volatile float yaw_ff_kick_decay_tau_s;
extern volatile float yaw_ff_velocity;
extern volatile float yaw_ff_inertia;
extern volatile float yaw_reverse_torque;
extern volatile float yaw_reverse_time_s;
extern volatile float yaw_brake_gain;
extern volatile float yaw_brake_extra_max;
extern volatile float yaw_zero_damping;
extern volatile float yaw_debug_ff;
void YawCompReset(void);
float YawComp(float angle, float speed, float ref);
