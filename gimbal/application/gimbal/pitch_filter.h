#pragma once
// 只在 500 Hz 控制任务中更新。
void PitchFilterInit(void);
void PitchFilterReset(void);
void PitchFilterPrime(float velocity); // 重新使能时按当前速度预置低通和陷波
float PitchFilter(float velocity);
