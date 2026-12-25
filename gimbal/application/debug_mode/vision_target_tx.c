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
#define VISION_HEARTBEAT_MS 20u
#define VISION_FF_ID 0x319u
static CANInstance *link, *ff_link;
volatile uint32_t vision_tx_drops;

void VisionTargetTxInit(void)
{
    CAN_Init_Config_s cfg = {.can_handle = &hcan1, .tx_id = VISION_CAN_ID, .rx_id = 0x318u};
    link = CANRegister(&cfg);
    cfg.tx_id = VISION_FF_ID;
    cfg.rx_id = 0x31Au;
    ff_link = CANRegister(&cfg);
}

// 与固件 EularAngleToQuaternion 同式：P 参数绕四元数 x 轴、+P 使体 y 轴朝世界 +z 抬起（抬头为正）。
static void BuildVisionQuat(float yaw_deg, float pitch_up_deg, float roll_deg, float out[4])
{
    const float k = 0.01745329252f * 0.5f;
    const float cy = cosf(yaw_deg * k), sy = sinf(yaw_deg * k);
    const float cp = cosf(pitch_up_deg * k), sp = sinf(pitch_up_deg * k);
    const float cr = cosf(roll_deg * k), sr = sinf(roll_deg * k);
    out[0] = cp * cr * cy + sp * sr * sy;
    out[1] = sp * cr * cy - cp * sr * sy;
    out[2] = sp * cr * sy + cp * sr * cy;
    out[3] = cp * cr * sy - sp * sr * cy;
}

void VisionTargetUpdate(float roll_code_deg, float yaw_deg, float gyro_z, float pitch_deg, float gyro_y)
{
    static uint32_t sent_count, last_ms;
    static uint8_t sent_mode, sent_enable, initialized;
    float q_send[4];
    // C 板绕竖直轴转 90°：物理俯仰落在原 Roll 槽（pitch_deg 上仰为正）、侧倾在原 Pitch 槽。
    // 重排回云台俯仰/横滚槽位，四元数、标量 pitch/pitch_vel 与上位机统一为抬头为正。
    uint8_t ready = pitch_imu_sign == -1 && pitch_imu_zero_deg == 0.f &&
                    isfinite(roll_code_deg) && isfinite(pitch_deg) && isfinite(yaw_deg) &&
                    isfinite(gyro_y) && isfinite(gyro_z);
    if (ready)
    {
        BuildVisionQuat(yaw_deg, pitch_deg, roll_code_deg, q_send);
        SPProtocolSend(q_send, yaw_deg / PITCH_DEG_PER_RAD, gyro_z, pitch_deg / PITCH_DEG_PER_RAD, -gyro_y);
    }
    SPSnapshot s;
    uint8_t fresh = SPProtocolGetSnapshot(&s) && ready && BenchVisionAllowed();
    uint8_t mode = fresh ? s.target.mode : 0;
    uint8_t enable = BenchOutputAllowed();
    uint32_t now = HAL_GetTick();
    // 新视觉帧、模式/使能变化立即发；20 ms 周期心跳供底盘确认跨板使能链路在线。
    if (initialized && sent_count == s.count && sent_mode == mode &&
        sent_enable == enable && now - last_ms < VISION_HEARTBEAT_MS) return;
    if (!link || GimbalImuCommandIsBusy()) return;
    uint8_t *p = link->tx_buff;
    float yaw = fresh ? s.target.yaw : 0.f;
    memcpy(p, &yaw, 4);
    p[4] = (uint8_t)s.count;
    p[5] = (uint8_t)(s.count >> 8);
    p[6] = mode;
    p[7] = enable;
    taskENTER_CRITICAL();
    uint8_t ok = !GimbalImuCommandIsBusy() && HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) &&
                 CANTransmit(link, 0.f);
    // 角度和使能优先。心跳不刷新旧前馈，邮箱不足时由底盘本地估算。
    if (ok && fresh && (!initialized || sent_count != s.count) && ff_link)
    {
        int16_t vel = (int16_t)lroundf(fmaxf(-32.767f, fminf(32.767f, s.target.yaw_vel)) * 1000.f);
        uint8_t *ff = ff_link->tx_buff;
        memcpy(ff, p + 4, 2);
        memcpy(ff + 2, &vel, 2);
        memcpy(ff + 4, &s.target.yaw_acc, 4);
        if (!HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) || !CANTransmit(ff_link, 0.f))
            ++vision_tx_drops;
    }
    taskEXIT_CRITICAL();
    if (ok)
    {
        sent_count = s.count;
        sent_mode = mode;
        sent_enable = enable;
        last_ms = now;
        initialized = 1;
    }
    else ++vision_tx_drops;
}

uint8_t VisionPitchMotion(float *target, float *rate, float *acc)
{
    SPSnapshot s;
    if (!BenchVisionAllowed() || !SPProtocolGetSnapshot(&s)) return 0;
    // 上位机与本机闭环约定均为抬头（上仰）为正，直接取用。
    *target = s.target.pitch;
    *rate = s.target.pitch_vel;
    *acc = s.target.pitch_acc;
    return 1;
}

uint8_t VisionPitchTarget(float *target)
{
    float rate, acc;
    return VisionPitchMotion(target, &rate, &acc);
}
#endif
