#pragma once
#include <stdint.h>

// DBUS 鼠标 Y 下正。每份位移仅作用一拍，输出上仰为正，待联调。
#define DT7_PITCH_RATE_PER_COUNT 0.04f
float GimbalMousePitch(int16_t y);
