#pragma once
// 返回归一化上仰方向的力矩，单位 N·m。
float PitchFeedforward(float angle, float velocity, float speed_ref);
void PitchFeedforwardReset(void);
