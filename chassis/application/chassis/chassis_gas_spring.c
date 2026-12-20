#include "chassis_gas_spring.h"
#include "gas_spring_table.h"
#include <math.h>

volatile GasSpringDebug gas_dbg[2];
volatile uint8_t gas_model_enable = 1;
volatile uint8_t gas_static_enable = 1;
volatile uint8_t gas_hyst_enable = 1;

/* 控制量不从 EP 可写的调试镜像回读。 */
static float static_n[2], hysteresis_n[2];

static float interpolate(const float *table, unsigned i, float fraction)
{
    return table[i] + fraction * (table[i + 1] - table[i]);
}

float GasSpring_Estimate(GasSpringSide side, float length_m, float velocity_mps)
{
    if ((unsigned)side > GAS_RIGHT) return 0.0f;
    GasSpringDebug d = {.length_m = length_m, .velocity_mps = velocity_mps};
    /* 超出两杆可达域或输入异常时，不保留上一拍的力。 */
    if (!isfinite(length_m) || !isfinite(velocity_mps) ||
        length_m <= 0.040f || length_m >= 0.460f)
    {
        static_n[side] = hysteresis_n[side] = 0.0f;
        gas_dbg[side] = d;
        return 0.0f;
    }

    /* 表外保持最近端点，避免边界附近的编码器跳动导致整项阶跃。 */
    float mm = length_m * 1000.0f;
    d.endpoint = mm < GAS_FIRST_MM || mm > GAS_LAST_MM;
    if (mm < GAS_FIRST_MM) mm = GAS_FIRST_MM;
    if (mm > GAS_LAST_MM) mm = GAS_LAST_MM;
    unsigned i = (unsigned)mm - GAS_FIRST_MM;
    if (i == GAS_LAST_MM - GAS_FIRST_MM) --i;
    float fraction = mm - (float)(GAS_FIRST_MM + i);
    float ratio = interpolate(gas_ratio, i, fraction);
    d.transmission_ratio = ratio;
    d.compression_speed_mps = -ratio * velocity_mps;
    d.static_force_n = interpolate(side == GAS_LEFT ? gas_static_left : gas_static_right,
                                   i, fraction);
    d.hysteresis_force_n = ratio * gas_hyst_n[side] *
                           tanhf(d.compression_speed_mps / GAS_EPS_MPS);
    d.total_force_n = d.static_force_n + d.hysteresis_force_n;
    static_n[side] = d.static_force_n;
    hysteresis_n[side] = d.hysteresis_force_n;
    d.valid = 1;
    gas_dbg[side] = d;
    return d.total_force_n;
}

float GasSpring_Command(GasSpringSide side, float target_n, uint8_t enabled)
{
    if ((unsigned)side > GAS_RIGHT) return target_n;
    volatile GasSpringDebug *d = &gas_dbg[side];
    float motor_n = target_n;
    if (enabled)
    {
        if (gas_static_enable) motor_n -= static_n[side];
        if (gas_hyst_enable) motor_n -= hysteresis_n[side];
    }
    d->target_force_n = target_n;
    d->motor_force_n = motor_n;
    return motor_n;
}
