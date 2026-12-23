#pragma once
#include <stdint.h>
void VisionTargetRxInit(void);
uint8_t VisionYawTarget(float feedback, float *target);
