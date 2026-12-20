#include "yaw_ident.h"
#include "gimbal_yaw.h"
#include <math.h>

// 只记录单次单方向试验。未辨识前全部激励默认 0。
volatile float yaw_ramp_rate;
volatile float yaw_ramp_breakaway;
volatile float yaw_inertia_torque;
volatile float yaw_inertia_friction;
volatile float yaw_inertia_j;
volatile uint8_t yaw_ident_done;
static uint32_t base_ms;
static float base_speed;

void YawIdentReset(void)
{
    yaw_ident_done = 0;
    base_ms = 0;
}

// 终止后保持零力矩，重新选择实验才允许新一组。
float YawIdentify(uint8_t ramp, uint32_t ms, float travel, float speed)
{
    if (yaw_ident_done) return 0;
    if (ms >= 3000 || fabsf(travel) >= 0.25f || fabsf(speed) >= 1.0f)
    {
        yaw_ident_done = 2;
        return 0;
    }
    if (ramp)
    {
        const float torque = yaw_ramp_rate * (float)ms * 0.001f;
        if (fabsf(torque) > yaw_torque_max)
            yaw_ident_done = 2;
        else if (fabsf(speed) >= 0.05f)
        {
            yaw_ramp_breakaway = torque;
            yaw_ident_done = 1;
        }
        return yaw_ident_done ? 0 : torque;
    }
    const float torque = yaw_inertia_torque;
    const float direction = torque < 0 ? -1.0f : 1.0f;
    if (fabsf(torque) > yaw_torque_max || fabsf(torque) <= fabsf(yaw_inertia_friction))
    {
        yaw_ident_done = 2;
        return 0;
    }
    if (!base_ms && speed * direction >= 0.1f)
    {
        base_speed = speed;
        base_ms = ms;
    }
    if (base_ms && speed * direction >= 0.5f)
    {
        yaw_ident_done = 2;
        if (ms > base_ms && (speed - base_speed) * direction > 0)
        {
            yaw_inertia_j = (fabsf(torque) - fabsf(yaw_inertia_friction)) *
                            (ms - base_ms) * 0.001f / fabsf(speed - base_speed);
            yaw_ident_done = 1;
        }
        return 0;
    }
    return torque;
}
