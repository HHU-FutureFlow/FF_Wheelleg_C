#pragma once
#include "axis_test.h"
extern volatile uint8_t pitch_pid_enable;
extern volatile uint8_t pitch_step_test;
extern volatile uint8_t pitch_sine_test;
extern volatile float pitch_sine_amp;
extern volatile float pitch_sine_hz;
extern volatile uint8_t pitch_speed_test;
extern volatile float pitch_speed_test_gear;
extern volatile uint8_t pitch_speed_test_result;
extern volatile uint8_t pitch_speed_test_state;
extern volatile uint8_t pitch_test_conflict;
AxisTestInput PitchTestUpdate(uint8_t permitted, float angle, float velocity);
