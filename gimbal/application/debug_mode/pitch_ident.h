#pragma once
#include "axis_test.h"
extern volatile uint8_t pitch_ramp_test;
extern volatile float pitch_ramp_up_last;
extern volatile float pitch_ramp_down_last;
extern volatile float pitch_ramp_up_avg;
extern volatile float pitch_ramp_down_avg;
extern volatile float pitch_ramp_gravity;
extern volatile float pitch_ramp_friction;
extern volatile uint8_t pitch_ramp_group;
extern volatile uint8_t pitch_ramp_done;
extern volatile uint8_t pitch_ramp_up_fail_last;
extern volatile uint8_t pitch_ramp_down_fail_last;
extern volatile uint8_t pitch_inertia_test;
extern volatile float pitch_inertia_torque;
extern volatile uint8_t pitch_inertia_hold;
extern volatile float pitch_inertia_v0;
extern volatile float pitch_inertia_v1;
extern volatile float pitch_inertia_gravity;
extern volatile float pitch_inertia_friction;
extern volatile float pitch_inertia_alpha;
extern volatile float pitch_inertia_j;
extern volatile float pitch_inertia_j_avg;
extern volatile uint8_t pitch_inertia_group;
extern volatile uint8_t pitch_inertia_done;
void PitchIdentReset(void);
float PitchInertia(float angle, float velocity);
float PitchRamp(float angle);
