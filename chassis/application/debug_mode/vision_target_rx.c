#ifndef GIMBAL_BENCH
#include "robot_def.h"
#endif
#if GIMBAL_BENCH
#include "vision_target_rx.h"
#include "gimbal_imu_rx.h"
#include "bsp_can.h"
#include "user_lib.h"
#include <math.h>
#include <string.h>

#define VISION_CAN_ID 0x317u
#define VISION_FF_ID 0x319u
#define VISION_TIMEOUT_MS 80u
typedef struct {
    float yaw, yaw_vel, yaw_acc;
    uint32_t tick, fresh_tick, ff_tick;
    uint16_t ff_seq;
    uint8_t ff_valid;
    uint16_t seq;
    uint8_t enable, valid;
} VisionYaw;
volatile VisionYaw vision_yaw_rx;

// 允许两帧任意先后抵达。仅 0x317 能更新目标与使能心跳。
static void ReceiveFeedforward(CANInstance *can)
{
    if (can->rx_len != 8) return;
    const uint8_t *p = can->rx_buff;
    int16_t vel;
    float acc;
    memcpy(&vel, p + 2, 2);
    memcpy(&acc, p + 4, 4);
    vision_yaw_rx.ff_valid = 0;
    if (!isfinite(acc)) return;
    vision_yaw_rx.ff_seq = p[0] | ((uint16_t)p[1] << 8);
    vision_yaw_rx.yaw_vel = vel * .001f;
    vision_yaw_rx.yaw_acc = acc;
    vision_yaw_rx.ff_tick = HAL_GetTick();
    vision_yaw_rx.ff_valid = 1;
}

static void ReceiveTarget(CANInstance *can)
{
    if (can->rx_len != 8) return;
    const uint8_t *p = can->rx_buff;
    float yaw;
    memcpy(&yaw, p, 4);
    if (!isfinite(yaw) || fabsf(yaw) > 3.142f) return;
    uint16_t seq = p[4] | ((uint16_t)p[5] << 8);
    uint32_t now = HAL_GetTick();
    uint8_t target_valid = p[7] == 1u && (p[6] == 1u || p[6] == 2u);
    // 同一视觉帧的 20 ms 心跳只续跨板许可，不延长目标寿命。
    const uint8_t new_target = !vision_yaw_rx.valid || seq != vision_yaw_rx.seq;
    vision_yaw_rx.tick = now;
    vision_yaw_rx.seq = seq;
    vision_yaw_rx.enable = p[7] == 1;
    vision_yaw_rx.valid = target_valid;
    if (target_valid)
    {
        vision_yaw_rx.yaw = yaw;
        if (new_target) vision_yaw_rx.fresh_tick = now;
    }
}

void VisionTargetRxInit(void)
{
    CAN_Init_Config_s cfg = {.can_handle = &hcan1, .rx_id = VISION_CAN_ID, .tx_id = 0x318u,
                             .can_module_callback = ReceiveTarget};
    CANRegister(&cfg);
    cfg.rx_id = VISION_FF_ID;
    cfg.tx_id = 0x31Au;
    cfg.can_module_callback = ReceiveFeedforward;
    CANRegister(&cfg);
}

uint8_t VisionBenchEnabled(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    VisionYaw s = vision_yaw_rx;
    __set_PRIMASK(mask);
    return s.enable && HAL_GetTick() - s.tick < VISION_TIMEOUT_MS;
}

uint8_t VisionYawTarget(float feedback, VisionYawCommand *target)
{
    *target = (VisionYawCommand){.angle = feedback};
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    VisionYaw s = vision_yaw_rx;
    __set_PRIMASK(mask);
    if (!s.valid || HAL_GetTick() - s.tick >= VISION_TIMEOUT_MS ||
        HAL_GetTick() - s.fresh_tick >= VISION_TIMEOUT_MS ||
        !gimbal_imu_online || !isfinite(feedback) || !isfinite(yaw_imu_angle)) return 0;
    // 视觉与原始 IMU 同零点，台架反馈另有编码器对齐偏移。
    target->angle = feedback + WrapPi(s.yaw - yaw_imu_angle);
    if (s.ff_valid && s.seq == s.ff_seq && HAL_GetTick() - s.ff_tick < VISION_TIMEOUT_MS)
    {
        target->vel = s.yaw_vel;
        target->acc = s.yaw_acc;
        target->ff_valid = 1;
    }
    return 1;
}
#endif
