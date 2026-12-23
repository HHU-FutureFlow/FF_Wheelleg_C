#pragma once
#include <stdint.h>
#include <math.h>
#include <user_lib.h>

// 连续目标角 rad，每个新目标样本调用一次，dt 为样本间隔 s。
// 不对多圈目标做回绕。重置或无效输入后的首帧只重建差分基准。
typedef struct {
    float previous, raw, filtered;
    uint8_t valid;
} TargetRate;

static inline float TargetRateUpdate(TargetRate *s, float target, float dt,
                                     float cutoff, float limit)
{
    if (!isfinite(target) || !isfinite(dt) || dt <= 0 ||
        !isfinite(cutoff) || cutoff <= 0 || !isfinite(limit) || limit <= 0)
    {
        *s = (TargetRate){0};
        return 0;
    }
    if (!s->valid)
    {
        *s = (TargetRate){.previous = target, .valid = 1};
        return 0;
    }
    s->raw = (target - s->previous) / dt;
    s->previous = target;
    if (!isfinite(s->raw))
    {
        *s = (TargetRate){0};
        return 0;
    }
    // 先限幅，防止方波边沿被滤波器积成持续的大速度指令。
    const float sample = fmaxf(-limit, fminf(limit, s->raw));
    const float alpha = 1.f - expf(-6.283185307f * cutoff * dt);
    const float y = LowPassStep(s->filtered, sample, alpha);
    s->filtered = fmaxf(-limit, fminf(limit, y));
    return s->filtered;
}
