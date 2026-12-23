#ifndef GIMBAL_BENCH
#include "robot_def.h"
#endif
#if GIMBAL_BENCH
#include "vision_target_tx.h"
#include "sp_protocol.h"
#include "gimbal_imu_tx.h"
#include "pitch_imu.h"
#include "bsp_can.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

#define VISION_CAN_ID 0x317u
static CANInstance *link;
volatile uint32_t vision_tx_drops;

void VisionTargetTxInit(void)
{
    CAN_Init_Config_s cfg = {.can_handle = &hcan1, .tx_id = VISION_CAN_ID, .rx_id = 0x318u};
    link = CANRegister(&cfg);
}

void VisionTargetUpdate(const float q[4], float yaw_deg, float gyro_z, float pitch_deg, float gyro_y)
{
    static uint32_t sent_count;
    static uint8_t sent_valid;
    // 本机抬头时 Roll 变负，恰与视觉的 ZYX pitch 同向。只在默认标定下透传原四元数。
    uint8_t ready = pitch_imu_sign == -1 && pitch_imu_zero_deg == 0.f &&
                    isfinite(pitch_deg) && isfinite(yaw_deg) && isfinite(gyro_y) && isfinite(gyro_z);
    if (ready)
        SPProtocolSend(q, yaw_deg / PITCH_DEG_PER_RAD, gyro_z, -pitch_deg / PITCH_DEG_PER_RAD, gyro_y);
    SPSnapshot s;
    uint8_t valid = SPProtocolGetSnapshot(&s) && ready;
    if (sent_count == s.count && sent_valid == valid) return;
    // 不重复刷新旧帧。失效单独通知，板间断线由接收端自行超时。
    if (!link || GimbalImuCommandIsBusy()) return;
    uint8_t *p = link->tx_buff;
    memcpy(p, &s.target.yaw, 4);
    p[4] = (uint8_t)s.count;
    p[5] = (uint8_t)(s.count >> 8);
    p[6] = s.target.mode;
    p[7] = valid;
    taskENTER_CRITICAL();
    uint8_t ok = !GimbalImuCommandIsBusy() && HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) &&
                 CANTransmit(link, 0.f);
    taskEXIT_CRITICAL();
    if (ok) { sent_count = s.count; sent_valid = valid; }
    else ++vision_tx_drops;
}

uint8_t VisionPitchTarget(float *target)
{
    SPSnapshot s;
    if (!pitch_angle_source || !pitch_imu_online || pitch_imu_sign != -1 ||
        pitch_imu_zero_deg != 0.f || !SPProtocolGetSnapshot(&s)) return 0;
    *target = -s.target.pitch;
    return 1;
}
#endif
