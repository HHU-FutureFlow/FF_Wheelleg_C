#pragma once
#include <stdint.h>
extern volatile uint8_t yaw_pid_enable;
extern volatile uint8_t yaw_step_test;
extern volatile uint8_t yaw_speed_test;
extern volatile uint8_t yaw_sine_test;
extern volatile uint8_t yaw_ramp_test;
extern volatile uint8_t yaw_inertia_test;
extern volatile uint8_t yaw_test_conflict;
extern volatile float yaw_speed_test_gear;
extern volatile float yaw_step_amp;
extern volatile float yaw_sine_amp;
extern volatile float yaw_sine_hz;
#include "axis_test.h"
AxisTestInput YawTestUpdate(uint8_t permitted, float angle, float speed);
