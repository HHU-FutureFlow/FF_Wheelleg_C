#include "yaw_test.h"
#include "yaw_ident.h"
#include "bsp_dwt.h"
#include <math.h>

volatile uint8_t yaw_pid_enable = 1; // 默认开：遥控器(SW0/失联)是唯一许可开关，此位仅在实验开关冲突时自清
volatile uint8_t yaw_step_test;
volatile uint8_t yaw_speed_test;
volatile uint8_t yaw_sine_test;
volatile uint8_t yaw_ramp_test;
volatile uint8_t yaw_inertia_test;
volatile uint8_t yaw_test_conflict;
volatile float yaw_speed_test_gear;
volatile float yaw_step_amp;
volatile float yaw_sine_amp;
volatile float yaw_sine_hz = 0.5f;

AxisTestInput YawTestUpdate(uint8_t permitted, float angle, float speed)
{
    static GimbalTestMode_e last;
    static float center;
    static uint32_t start;
    const uint32_t now = (uint32_t)DWT_GetTimeline_ms();
    yaw_test_conflict = !!yaw_step_test + !!yaw_speed_test + !!yaw_sine_test +
                        !!yaw_ramp_test + !!yaw_inertia_test > 1;
    if (yaw_test_conflict) yaw_pid_enable = 0;
    GimbalTestMode_e mode = !yaw_pid_enable ? TEST_IDLE :
        yaw_step_test ? TEST_STEP : yaw_sine_test ? TEST_SINE :
        yaw_speed_test ? TEST_SPEED : yaw_ramp_test ? TEST_RAMP :
        yaw_inertia_test ? TEST_INERTIA : TEST_REMOTE;
    if (mode != last)
    {
        last = mode;
        start = now;
        center = angle;
        YawIdentReset();
        return (AxisTestInput){0};
    }
    const uint32_t ms = now - start;
    float ref = 0;
    switch (mode)
    {
    case TEST_STEP:
        ref = center + ((ms / 3000u) % 2 ? -yaw_step_amp : yaw_step_amp);
        break;
    case TEST_SINE:
        ref = center + yaw_sine_amp * sinf(0.0062831853f * yaw_sine_hz * ms);
        break;
    case TEST_SPEED:
        ref = yaw_speed_test_gear;
        break;
    case TEST_RAMP:
    case TEST_INERTIA:
        ref = YawIdentify(mode == TEST_RAMP, ms, angle - center, speed);
        break;
    default:
        break;
    }
    return (AxisTestInput){mode, ref, 0};
}
