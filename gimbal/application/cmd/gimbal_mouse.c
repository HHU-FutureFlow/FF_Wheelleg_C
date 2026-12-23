#include "robot_def.h"
#if WHEELLEG_REMOTE_MODE == WHEELLEG_REMOTE_DBUS
#include "gimbal_mouse.h"
#include <math.h>

float GimbalMousePitch(int16_t y)
{
    return fmaxf(-1.f, fminf(1.f, -(float)y * DT7_PITCH_RATE_PER_COUNT));
}
#endif
