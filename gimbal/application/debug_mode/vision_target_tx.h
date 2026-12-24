#pragma once
#include <stdint.h>
extern volatile uint8_t bench_enable; // 唯一使能门控：默认 0，仅云台板写 1 同步使能两轴
void VisionTargetTxInit(void);
void VisionTargetUpdate(float roll_code_deg, float yaw_deg, float gyro_z, float pitch_deg, float gyro_y);
uint8_t VisionPitchTarget(float *target);
