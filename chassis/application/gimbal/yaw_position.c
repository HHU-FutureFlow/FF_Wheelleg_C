#include "yaw_position.h"
#include "user_lib.h"
#include <math.h>

// 两帧相差 0.5 rad 在 30 rad/s 下也需 16.7 ms，远超正常 2 ms 控制周期。
// 异常跳变先撤力，下一帧重新对齐，避免直接追赶旧目标。
#define YAW_JUMP_RAD 0.5f
#define RAD2DEG 57.29577951f

volatile float yaw_actual_angle;
volatile float yaw_relative_angle;
volatile uint8_t yaw_position_valid;
volatile float yaw_net_angle;
volatile int32_t yaw_net_turns;
volatile uint8_t yaw_history_valid;
// 度数镜像，仅供 EP 显示/准度核对，控制链路不消费。
volatile float yaw_actual_angle_deg;
volatile float yaw_relative_angle_deg;
volatile float yaw_net_angle_deg;

static float anchor_total, anchor_angle, last_total, last_zero;
static int8_t last_sign;
static uint8_t anchored, started;

void YawPositionReset(void)
{
    anchored = started = yaw_position_valid = yaw_history_valid = 0;
    yaw_net_angle = 0;
    yaw_net_turns = 0;
    yaw_actual_angle = yaw_relative_angle = 0;
}

uint8_t YawPositionUpdate(uint8_t online, float raw, float total, float zero, int8_t sign)
{
    if (!online || !isfinite(raw) || !isfinite(total) || !isfinite(zero) ||
        (sign != 1 && sign != -1))
    {
        anchored = yaw_position_valid = yaw_history_valid = 0;
        return 0;
    }
    if (anchored && (fabsf(total - last_total) > YAW_JUMP_RAD ||
                     zero != last_zero || sign != last_sign))
    {
        anchored = yaw_history_valid = 0;
        if (yaw_position_valid)
        {
            yaw_position_valid = 0;
            return 0;
        }
    }
    if (!anchored)
    {
        // 驱动计数可能跨电机重启残留。只用原始绝对位置定方向，累计量只取差值。
        anchor_angle = WrapPi(sign * (raw - zero));
        anchor_total = total;
        yaw_history_valid = !started;
        started = 1;
        last_zero = zero;
        last_sign = sign;
        anchored = 1;
    }
    // MIT 回绕周期为 25 rad，并非 2π 的整数倍，不能逐帧对 raw 直接取模。
    last_total = total;
    yaw_net_angle = sign * (total - anchor_total);
    yaw_net_turns = (int32_t)(yaw_net_angle / PI2);
    yaw_actual_angle = anchor_angle + yaw_net_angle;
    yaw_relative_angle = WrapPi(yaw_actual_angle);
    yaw_actual_angle_deg = yaw_actual_angle * RAD2DEG;
    yaw_relative_angle_deg = yaw_relative_angle * RAD2DEG;
    yaw_net_angle_deg = yaw_net_angle * RAD2DEG;
    yaw_position_valid = 1;
    return 1;
}
