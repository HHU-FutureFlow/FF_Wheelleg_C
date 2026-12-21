#pragma once
#include <stdint.h>

typedef enum { WAVE_SINE, WAVE_SQUARE, WAVE_RAMP } WaveType;
typedef enum { WAVE_SPEED, WAVE_ANGLE } WaveLoop;
typedef struct {
    uint8_t type, loop;
    float amp, period, offset, duty, phase;
} WaveConfig;
typedef struct {
    float center, cycles;
    uint32_t last_ms;
} WaveState;

// 时间戳来自板内 DWT，周期 s，相位 rad。返回 0 表示配置无效，应撤力。
uint8_t WaveNext(WaveState *state, WaveConfig cfg, uint32_t now, float *value);
