#include "gimbal_imu_tx.h"
#include "bsp_can.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

#define IMU_CAN_ID 0x315u

volatile uint32_t gimbal_imu_tx_drops;
static CANInstance *link_imu;
static uint16_t seq;
static volatile uint8_t command_busy;

// 0x312 分包发送者独占邮箱选择，INS 可抢占计算但不抢占 HAL 写邮箱。
void GimbalImuCommandBusy(uint8_t busy)
{
    command_busy = busy;
}

uint8_t GimbalImuCommandIsBusy(void) { return command_busy; }

static void PutWord(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

void GimbalImuTxInit(void)
{
    // BSP 按接收 ID 注册，保留 0x316 作空接收槽，不发送反向帧。
    CAN_Init_Config_s cfg = {.can_handle = &hcan1, .tx_id = IMU_CAN_ID, .rx_id = 0x316u};
    link_imu = CANRegister(&cfg);
}

void GimbalImuTxSend(float yaw_deg, float gyro_z_rad_s, float pitch_deg)
{
    // 序号按发布尝试递增，底盘可以发现发送失败造成的缺口。
    const uint16_t id = seq++;
    if (!link_imu || !(fabsf(yaw_deg) <= 180.001f && fabsf(pitch_deg) <= 180.001f &&
                       fabsf(gyro_z_rad_s) <= 32.767f))
    {
        ++gimbal_imu_tx_drops;
        return;
    }
    uint8_t *p = link_imu->tx_buff;
    PutWord(p, (uint16_t)(int16_t)lroundf(yaw_deg * 100));
    PutWord(p + 2, (uint16_t)(int16_t)lroundf(gyro_z_rad_s * 1000));
    PutWord(p + 4, (uint16_t)(int16_t)lroundf(pitch_deg * 100));
    PutWord(p + 6, id);

    // 与 0x312 共用 CAN1，邮箱忙时直接丢弃，不排队等待。
    taskENTER_CRITICAL();
    const uint8_t sent = !command_busy && HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) &&
                         CANTransmit(link_imu, 0.0f);
    taskEXIT_CRITICAL();
    if (!sent)
        ++gimbal_imu_tx_drops;
}
