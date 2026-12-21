#include "gimbal_wave.h"
#include <math.h>

uint8_t WaveNext(WaveState *s, WaveConfig c, uint32_t now, float *value)
{
    if (c.type > WAVE_RAMP || c.loop > WAVE_ANGLE ||
        !isfinite(c.period) || c.period < 0.004f || !isfinite(c.amp) || c.amp < 0 ||
        !isfinite(c.phase) || !isfinite(c.offset) ||
        (c.type == WAVE_SQUARE && !(c.duty > 0 && c.duty < 1)))
        return 0;

    // 累积相位，在线改周期不会按整个实验时长重新计算。
    s->cycles += (now - s->last_ms) * 0.001f / c.period;
    s->cycles -= floorf(s->cycles);
    s->last_ms = now;
    float p = s->cycles + c.phase / 6.283185307f;
    p -= floorf(p);
    float unit;
    switch (c.type)
    {
    case WAVE_SINE:   unit = sinf(6.283185307f * p); break;
    case WAVE_SQUARE: unit = p < c.duty ? 1.0f : -1.0f; break;
    default:          unit = 1 - 4 * fabsf(p - 0.25f - floorf(p + 0.25f)); break;
    }
    *value = (c.loop == WAVE_ANGLE ? s->center : 0) + c.offset + c.amp * unit;
    return isfinite(*value);
}
