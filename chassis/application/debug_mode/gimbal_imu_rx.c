#include "gimbal_imu_rx.h"
#include "bsp_can.h"
#include "yaw_position.h"
#include "user_lib.h"
#include <math.h>

#define IMU_CAN_ID 0x315u
#define IMU_RAD_PER_DEG 0.01745329252f

#if GIMBAL_BENCH
YAW_PARAM uint8_t yaw_angle_source = 1, yaw_speed_source = 1;
#endif
volatile float yaw_imu_angle, yaw_imu_angle_deg;
volatile float yaw_imu_speed, yaw_imu_speed_deg;
YAW_PARAM float yaw_imu_lpf_hz = 32.f; // 2026-12-22 8 Hz 台架验证，30→32 Hz
volatile float yaw_imu_speed_filtered;
volatile float pitch_imu_angle_deg;
volatile float yaw_imu_diff_deg;
volatile uint8_t gimbal_imu_online;
uint8_t gimbal_imu_restarted;
volatile uint32_t gimbal_imu_age_ms = UINT32_MAX;
volatile uint32_t gimbal_imu_rx_count, gimbal_imu_lost_count;
volatile uint16_t gimbal_imu_seq;

typedef struct {
    int16_t yaw, speed, pitch;
    uint16_t seq;
    uint32_t tick, count, lost, epoch;
} ImuFrame;

static volatile ImuFrame latest;
static uint32_t speed_tick, speed_count;

static void UpdateYawSpeed(const ImuFrame *frame, uint8_t restart)
{
    // 按接收时间更新，控制任务重复读取同一帧时不再推进滤波。
    if (!restart && frame->count == speed_count)
        return;
    const float raw = frame->speed * 0.001f;
    const float hz = yaw_imu_lpf_hz;
    const uint32_t elapsed_ms = frame->tick - speed_tick;
    yaw_imu_speed = raw;
    yaw_imu_speed_deg = raw / IMU_RAD_PER_DEG;
    if (restart || !isfinite(hz) || hz <= 0.0f)
        yaw_imu_speed_filtered = raw;
    else
    {
        const float alpha = 1.0f - expf(-6.283185307f * 0.001f * elapsed_ms * hz);
        yaw_imu_speed_filtered = LowPassStep(yaw_imu_speed_filtered, raw, alpha);
    }
    speed_tick = frame->tick;
    speed_count = frame->count;
}

static uint16_t GetWord(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

// 在每帧回调统计序号，避免把同一控制周期收到的多帧误判为丢包。
static void ReceiveImu(CANInstance *can)
{
    if (can->rx_len != 8)
        return;
    const uint8_t *p = can->rx_buff;
    const int16_t yaw = (int16_t)GetWord(p), pitch = (int16_t)GetWord(p + 4);
    const int16_t speed = (int16_t)GetWord(p + 2);
    if (yaw < -18000 || yaw > 18000 || pitch < -18000 || pitch > 18000 || speed == INT16_MIN)
        return;

    const uint16_t seq = GetWord(p + 6);
    const uint32_t now = HAL_GetTick();
    if (!latest.epoch || now - latest.tick >= GIMBAL_IMU_TIMEOUT_MS)
        ++latest.epoch;
    else
    {
        const uint16_t delta = (uint16_t)(seq - latest.seq);
        if (!delta || delta >= 0x8000u)
            return;
        latest.lost += delta - 1u;
    }
    latest.tick = now;
    latest.seq = seq;
    latest.yaw = yaw;
    latest.pitch = pitch;
    latest.speed = speed;
    ++latest.count;
}

void GimbalImuRxInit(void)
{
    CAN_Init_Config_s cfg = {.can_handle = &hcan1, .rx_id = IMU_CAN_ID,
                             .tx_id = 0x316u, .can_module_callback = ReceiveImu};
    CANRegister(&cfg);
}

void GimbalImuRxUpdate(void)
{
    static int32_t turns;
    static int16_t previous;
    static uint32_t epoch;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const ImuFrame f = latest;
    __set_PRIMASK(mask);
    gimbal_imu_restarted = 0;
    if (!f.epoch)
        return;

    gimbal_imu_age_ms = HAL_GetTick() - f.tick;
    gimbal_imu_rx_count = f.count;
    gimbal_imu_lost_count = f.lost;
    gimbal_imu_seq = f.seq;
    if (gimbal_imu_age_ms >= GIMBAL_IMU_TIMEOUT_MS)
    {
        gimbal_imu_online = 0;
        return;
    }
    // 以单圈角展开，断链后不臆测丢失圈数。保持 IMU 自身航向零点。
    if (epoch != f.epoch)
        turns = 0;
    else if (f.yaw - previous > 18000)
        --turns;
    else if (f.yaw - previous < -18000)
        ++turns;
    gimbal_imu_restarted = epoch != f.epoch;
    UpdateYawSpeed(&f, gimbal_imu_restarted);
    epoch = f.epoch;
    previous = f.yaw;
    yaw_imu_angle_deg = 360.0f * turns + f.yaw * 0.01f;
    yaw_imu_angle = yaw_imu_angle_deg * IMU_RAD_PER_DEG;
    pitch_imu_angle_deg = f.pitch * 0.01f;
    // 用当前单圈 IMU 角避免多圈浮点损失，不扣除两传感器的初始偏置。
    if (yaw_position_valid)
        yaw_imu_diff_deg = WrapPi(yaw_relative_angle - f.yaw * 0.01f * IMU_RAD_PER_DEG)
                           / IMU_RAD_PER_DEG;
    gimbal_imu_online = 1;
}
