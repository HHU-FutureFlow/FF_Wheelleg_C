#include "robot_def.h"
#if WHEELLEG_REMOTE_MODE == WHEELLEG_REMOTE_DBUS
#include "robot_keyboard.h"
#include "remote_control.h"
#include <math.h>

static const float speeds[] = DT7_SPEED_GEARS;
static const float lengths[] = DT7_LEG_GEARS;

static float StickFraction(int16_t raw)
{
    if (raw > 660 || raw < -660) return 0;
    if (raw > 20) return (raw - 20) / 640.f;
    if (raw < -20) return (raw + 20) / 640.f;
    return 0;
}

float RobotKeyboardYaw(int16_t mouse_x)
{
    // DBUS 解包后已经是左正，沿用 Yaw 许可的 ±1 rad/s。
    return fmaxf(-1.f, fminf(1.f, mouse_x * DT7_YAW_RATE_PER_COUNT));
}

void RobotKeyboardUpdate(RobotKeyboard *s, Chassis_Ctrl_Cmd_s *cmd,
                         float relative, uint8_t valid, float lead, float dt)
{
    const uint8_t keyboard = cmd->chassis_mode == CHASSIS_FOLLOW_GIMBAL_YAW;
    const uint8_t stick = cmd->chassis_mode == CHASSIS_DT7_STICK;
    if (!keyboard || !cmd->yaw_enable || cmd->park_command != CHASSIS_PARK_RUN)
    {
        // 保留档位，离开键鼠后不带回上次的小陀螺或倒车状态。
        s->active = s->spin = 0;
        s->follow = (ChassisFollow){0};
        if (!stick && !keyboard) return;
        if (!cmd->yaw_enable || cmd->park_command != CHASSIS_PARK_RUN)
        {
            cmd->chassis_mode = CHASSIS_NO_FOLLOW;
            cmd->vx = cmd->vy = cmd->wz = 0;
            cmd->spin_command = 0;
            return;
        }
        cmd->chassis_mode = CHASSIS_WHEELLEG_DRIVE;
        cmd->vx = StickFraction(cmd->stick.forward) * DT7_STICK_VX;
        cmd->wz = -StickFraction(cmd->stick.turn) * DT7_STICK_WZ;
        cmd->rc_forward = cmd->vx ? CHASSIS_RC_FORWARD_DEFLECTED : CHASSIS_RC_FORWARD_CENTERED;
        return;
    }

    const uint16_t keys = cmd->keyboard.keys;
    const uint16_t pressed = s->active ? keys & ~s->previous : 0;
    s->previous = keys;
    s->active = 1;
    if (pressed & (1u << Key_R)) s->spin ^= 1u;
    if (pressed & (1u << Key_C)) s->speed_gear = (s->speed_gear + 1u) % 3u;
    if (pressed & (1u << Key_Z)) s->leg_gear = (s->leg_gear + 1u) % 3u;

    cmd->leg_length_target = lengths[s->leg_gear];
    cmd->chassis_mode = CHASSIS_WHEELLEG_DRIVE;
    cmd->spin_command = s->spin ? 1 : 0;
    cmd->rc_forward = CHASSIS_RC_FORWARD_CENTERED;
    cmd->vx = cmd->vy = cmd->wz = 0;
    if (s->spin || !valid || !isfinite(relative))
    {
        // 小陀螺只给原旋转通道，失去相对角时不按未知方向平移。
        s->follow = (ChassisFollow){0};
        if (!s->spin) cmd->chassis_mode = CHASSIS_NO_FOLLOW;
        return;
    }
    const int f = ((keys >> Key_W) & 1) - ((keys >> Key_S) & 1);
    const int l = ((keys >> Key_A) & 1) - ((keys >> Key_D) & 1);
    const float speed = speeds[s->speed_gear] * ((keys & (1u << Key_Shift)) ? DT7_BOOST : 1.f);
    const float scale = speed * ((f && l) ? 0.70710678f : 1.f);
    float vx;
    const float error = ChassisFollowStep(&s->follow, f * scale, l * scale, relative, &vx);
    cmd->vx = vx;
    cmd->wz = (f || l) ? ChassisFollowTurn(error, lead, dt)
                        : ChassisFollowSmoothTurn(error, lead, dt);
    if (f || l) cmd->rc_forward = CHASSIS_RC_FORWARD_DEFLECTED;
}
#endif
