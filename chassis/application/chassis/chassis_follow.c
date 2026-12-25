#include "robot_def.h"
#if WHEELLEG_REMOTE_MODE == WHEELLEG_REMOTE_DBUS
#include "chassis_follow.h"
#include "user_lib.h"
#include <math.h>

float ChassisFollowStep(ChassisFollow *s, float forward, float left, float relative, float *speed)
{
    *speed = 0;
    if (!isfinite(relative) || !isfinite(forward) || !isfinite(left))
    {
        *s = (ChassisFollow){0};
        return 0;
    }
    const int f = (forward > 0) - (forward < 0);
    const int l = (left > 0) - (left < 0);
    if (!f && !l)
    {
        *s = (ChassisFollow){0};
        // 仅无按键跟随云台偏角加 ±10° 死区；超出后扣除死区边界，误差从零连续增长。
        const float err = WrapPi(relative);
        if (fabsf(err) <= FOLLOW_DEADZONE_RAD)
            return 0.f;
        return err - copysignf(FOLLOW_DEADZONE_RAD, err);
    }
    if (f != s->forward || l != s->left)
    {
        // 已转到位后反向保留机头。转向中换键则按新方向重新选头。
        const uint8_t opposite = f == -s->forward && l == -s->left;
        if (opposite && s->aligned && fabsf(WrapPi(relative + s->offset)) <= FOLLOW_MOVE_RAD)
            s->direction = -s->direction;
        else
        {
            s->direction = f < 0 ? -1 : 1;
            s->offset = atan2f(l * s->direction, f * s->direction);
            // 两键之间可能隔一帧全松。若仍精确朝向反方向，直接倒车。
            if (!s->forward && !s->left &&
                fabsf(WrapPi(relative + s->offset + PI)) <= FOLLOW_ALIGNED_RAD)
            {
                s->direction = -s->direction;
                s->offset = WrapPi(s->offset + PI);
            }
        }
        s->forward = f;
        s->left = l;
        s->aligned = 0;
    }
    const float error = WrapPi(relative + s->offset);
    const float distance = fabsf(error);
    if (distance <= FOLLOW_ALIGNED_RAD) s->aligned = 1;
    if (distance >= FOLLOW_MOVE_RAD) s->aligned = 0;
    else
    {
        const float fraction = .5f * (1.f + cosf(PI * distance / FOLLOW_MOVE_RAD));
        *speed = s->direction * hypotf(forward, left) * fraction;
    }
    return error;
}

float ChassisFollowTurn(float error, float target_lead, float dt)
{
    if (!(dt > 0) || !isfinite(error) || !isfinite(target_lead)) return 0;
    const float rate = WrapPi(error - target_lead) / dt;
    return fmaxf(-FOLLOW_MAX_WZ, fminf(FOLLOW_MAX_WZ, rate));
}
#endif
