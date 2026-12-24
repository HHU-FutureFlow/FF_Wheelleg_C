#pragma once
#include <stdint.h>
void VisionTargetRxInit(void);
uint8_t VisionBenchEnabled(void); // 云台板 bench_enable 经 CAN1 0x317 同步，80 ms 无 0x317 帧自动撤销
typedef struct {
    float angle, vel, acc; // rad、rad/s、rad/s²
    uint8_t ff_valid;
} VisionYawCommand;
uint8_t VisionYawTarget(float feedback, VisionYawCommand *target);
