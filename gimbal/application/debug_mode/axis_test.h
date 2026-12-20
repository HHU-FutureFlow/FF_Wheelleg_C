#pragma once
#include <stdint.h>

// 调试输入选择。每拍只允许一条控制路径，力矩最终由正式模块统一限幅和下发。
typedef enum { TEST_IDLE, TEST_REMOTE, TEST_SPEED, TEST_STEP, TEST_SINE,
               TEST_RAMP, TEST_INERTIA } GimbalTestMode_e;
typedef struct {
    GimbalTestMode_e mode;
    float value; // 速度 rad/s、角度 rad 或辨识力矩 N·m
    uint8_t brake;
} AxisTestInput;
