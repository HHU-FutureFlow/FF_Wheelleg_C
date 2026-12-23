#pragma once
#include <stdint.h>
void VisionTargetTxInit(void);
void VisionTargetUpdate(const float q[4], float yaw_deg, float gyro_z, float pitch_deg, float gyro_y);
uint8_t VisionPitchTarget(float *target);
