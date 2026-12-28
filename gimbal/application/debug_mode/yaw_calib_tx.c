#include "robot_def.h"
#if GIMBAL_BENCH
#include "yaw_calib_tx.h"
#include "imu_yaw_zero_rx.h"
#include "gimbal_imu_tx.h"
#include "ins_task.h"
#include "bsp_can.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

static CANInstance *calib_link;
static uint8_t frames[3][8], page = 3, sequence;
static uint32_t snapshot_ms;

void YawCalibTxInit(void)
{
    CAN_Init_Config_s cfg = {.can_handle = &hcan1, .tx_id = 0x31Fu, .rx_id = 0x320u};
    calib_link = CANRegister(&cfg);
}

void YawCalibTxStep(uint8_t valid)
{
    if (!calib_link) return;
    const uint32_t now = HAL_GetTick();
    if (now - snapshot_ms >= 50u)
    {
        snapshot_ms = now;
        page = 3;
        uint32_t count;
        const float target = ImuYawZeroLastTarget(&count);
        const float raw = QEKF_INS.Yaw, offset = ins_yaw_offset_deg, smooth = imu_zero_smooth_deg;
        if (!valid || !(fabsf(raw) <= 180.001f) || !(fabsf(target) <= 180.001f) ||
            !isfinite(offset) || !isfinite(smooth)) return;

        // CAN1 0x31F 小端。每帧为序号、页号、4 字节主量、2 字节附加角（0.01°）。
        const int16_t heading = (int16_t)lroundf(raw * 100.f);
        const int16_t goal = (int16_t)lroundf(target * 100.f);
        ++sequence;
        for (uint8_t i = 0; i < 3; ++i)
        {
            frames[i][0] = sequence;
            frames[i][1] = i;
        }
        memcpy(frames[0] + 2, &offset, 4);
        memcpy(frames[0] + 6, &heading, 2);
        memcpy(frames[1] + 2, &smooth, 4);
        memcpy(frames[1] + 6, &goal, 2);
        memcpy(frames[2] + 2, &count, 4);
        page = 0;
    }
    // 留出控制邮箱，拥塞时最多尝试 10 ms，旧批次直接放弃。
    if (page >= 3 || now - snapshot_ms >= 10u) return;
    memcpy(calib_link->tx_buff, frames[page], 8);
    taskENTER_CRITICAL();
    if (!GimbalImuCommandIsBusy() && HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) >= 2 &&
        CANTransmit(calib_link, 0.f))
        ++page;
    taskEXIT_CRITICAL();
}
#endif
