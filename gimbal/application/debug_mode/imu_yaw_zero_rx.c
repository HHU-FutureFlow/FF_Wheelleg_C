#include "robot_def.h"
#if GIMBAL_BENCH
#include "imu_yaw_zero_rx.h"
#include "ins_task.h"
#include "bsp_can.h"
#include <math.h>
#include <string.h>

#define IMU_ZERO_CAN_ID 0x31Du
#define IMU_ZERO_DUMMY_TX 0x31Eu
#define IMU_ZERO_TIMEOUT_MS 50u

volatile float imu_zero_track_deg_per_s = 500.f;
volatile float imu_zero_smooth_deg = 0.f;
volatile uint32_t imu_zero_rx_count = 0;

typedef struct
{
    float target;
    uint32_t tick;
    uint16_t seq;
    uint8_t active, seen;
} ImuZeroCmd;

static volatile ImuZeroCmd cmd_rx;
static uint8_t tracking;

static float wrap_deg180(float d)
{
    while (d > 180.f) d -= 360.f;
    while (d <= -180.f) d += 360.f;
    return d;
}

static void ReceiveImuZero(CANInstance *can)
{
    if (can->rx_len != 8)
        return;
    float target;
    memcpy(&target, can->rx_buff, 4);
    if (!isfinite(target) || fabsf(target) > 180.001f)
        return;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    cmd_rx.target = target;
    cmd_rx.seq = (uint16_t)(can->rx_buff[4] | ((uint16_t)can->rx_buff[5] << 8));
    cmd_rx.active = can->rx_buff[6] != 0;
    cmd_rx.tick = HAL_GetTick();
    cmd_rx.seen = 1;
    imu_zero_rx_count++;
    __set_PRIMASK(mask);
}

float ImuYawZeroLastTarget(uint32_t *count)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const float target = cmd_rx.target;
    *count = imu_zero_rx_count;
    __set_PRIMASK(mask);
    return target;
}

void ImuYawZeroRxInit(void)
{
    CAN_Init_Config_s cfg = {.can_handle = &hcan1, .tx_id = IMU_ZERO_DUMMY_TX,
                             .rx_id = IMU_ZERO_CAN_ID, .can_module_callback = ReceiveImuZero};
    CANRegister(&cfg);
}

void ImuYawZeroRxStep(void)
{
    ImuZeroCmd s;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    s.target = cmd_rx.target;
    s.tick = cmd_rx.tick;
    s.seq = cmd_rx.seq;
    s.active = cmd_rx.active;
    s.seen = cmd_rx.seen;
    __set_PRIMASK(mask);

    const uint8_t fresh = s.seen && s.active && (HAL_GetTick() - s.tick < IMU_ZERO_TIMEOUT_MS);
    if (!fresh)
    {
        tracking = 0; // 冻结偏置，INS 之后按陀螺积分自由连续积分
        return;
    }

    // 用未偏移的连续角 QEKF_INS.YawTotalAngle 计算偏置，跨 ±180° 不会引入半圈歧义。
    if (!tracking)
    {
        imu_zero_smooth_deg = QEKF_INS.YawTotalAngle - ins_yaw_offset_deg;
        tracking = 1;
    }
    float rate = imu_zero_track_deg_per_s;
    if (!isfinite(rate) || rate < 50.f) rate = 50.f;
    if (rate > 1000.f) rate = 1000.f;
    const float step_max = rate * 0.001f; // 1 kHz 调用周期 1 ms
    const float err = wrap_deg180(s.target - wrap_deg180(imu_zero_smooth_deg));
    float step = fminf(step_max, fmaxf(-step_max, err));
    imu_zero_smooth_deg += step;
    ins_yaw_offset_deg = QEKF_INS.YawTotalAngle - imu_zero_smooth_deg;
}
#endif
