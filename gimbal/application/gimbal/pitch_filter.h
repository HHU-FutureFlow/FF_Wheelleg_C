#pragma once
// 只在 500 Hz 控制任务中更新。
void PitchFilterInit(void);
void PitchFilterReset(void);
float PitchFilter(float velocity);
