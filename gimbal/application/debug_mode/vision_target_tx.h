#pragma once
#include <stdint.h>
// DT7 未连接时允许自瞄。在线时左上拨撤力，右上拨才允许视觉。
uint8_t BenchOutputAllowed(void);
uint8_t BenchVisionAllowed(void);
void VisionTargetTxInit(void);
void VisionTargetUpdate(float roll_code_deg, float yaw_deg, float gyro_z, float pitch_deg, float gyro_y);
uint8_t VisionPitchMotion(float *angle, float *rate, float *acc);
uint8_t VisionPitchTarget(float *target);
