#include "robot_def.h"
#if GIMBAL_BENCH
#include "yaw_calib_rx.h"
#include "bsp_can.h"
#include <math.h>
#include <string.h>

volatile float yaw_imu_raw_deg, yaw_imu_offset_deg;
volatile float yaw_imu_zero_target_deg, yaw_imu_zero_smooth_deg;
volatile uint32_t yaw_imu_zero_rx_count, yaw_calib_age_ms = UINT32_MAX;
volatile uint8_t yaw_calib_online;

typedef struct
{
    float offset, smooth;
    int16_t heading, goal;
    uint32_t count, tick;
    uint8_t valid;
} CalibSnapshot;

static volatile CalibSnapshot complete;

static void ReceiveCalib(CANInstance *can)
{
    static CalibSnapshot pending;
    static uint8_t seq, pages;
    const uint8_t *p = can->rx_buff;
    if (can->rx_len != 8 || p[1] > 2) return;
    const uint32_t now = HAL_GetTick();
    // 相同序号且 20 ms 内收齐才发布，防止掉帧、重启或序号回绕拼接旧值。
    if (!pages || seq != p[0] || now - pending.tick >= 20u)
    {
        seq = p[0];
        pages = 0;
        pending.tick = now;
    }
    switch (p[1])
    {
    case 0:
        memcpy(&pending.offset, p + 2, 4);
        memcpy(&pending.heading, p + 6, 2);
        break;
    case 1:
        memcpy(&pending.smooth, p + 2, 4);
        memcpy(&pending.goal, p + 6, 2);
        break;
    case 2:
        memcpy(&pending.count, p + 2, 4);
        break;
    }
    pages |= 1u << p[1];
    if (pages != 7) return;
    pages = 0;
    if (!isfinite(pending.offset) || !isfinite(pending.smooth) ||
        pending.heading < -18000 || pending.heading > 18000 ||
        pending.goal < -18000 || pending.goal > 18000) return;
    pending.valid = 1;
    complete = pending;
}

void YawCalibRxInit(void)
{
    CAN_Init_Config_s cfg = {.can_handle = &hcan1, .tx_id = 0x320u, .rx_id = 0x31Fu,
                             .can_module_callback = ReceiveCalib};
    CANRegister(&cfg);
}

void YawCalibRxUpdate(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const CalibSnapshot s = complete;
    __set_PRIMASK(mask);
    if (!s.valid) return;
    yaw_calib_age_ms = HAL_GetTick() - s.tick;
    yaw_calib_online = yaw_calib_age_ms < 150u;
    yaw_imu_raw_deg = s.heading * 0.01f;
    yaw_imu_offset_deg = s.offset;
    yaw_imu_zero_target_deg = s.goal * 0.01f;
    yaw_imu_zero_smooth_deg = s.smooth;
    yaw_imu_zero_rx_count = s.count;
}
#endif
