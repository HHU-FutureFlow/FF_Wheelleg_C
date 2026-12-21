#pragma once
#include <stdint.h>
extern volatile float yaw_ramp_rate;
extern volatile float yaw_ramp_breakaway;
extern volatile float yaw_inertia_torque;
extern volatile float yaw_inertia_friction;
extern volatile float yaw_inertia_j;
extern volatile uint8_t yaw_ident_done;
void YawIdentReset(void);
float YawIdentify(uint8_t ramp, uint32_t ms, float travel, float speed);
