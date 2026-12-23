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
#define VISION_TIMEOUT_MS 80u
typedef struct {
    float yaw;
    uint32_t tick;
    uint16_t seq;
    uint8_t valid;
} VisionYaw;
volatile VisionYaw vision_yaw_rx;

static void ReceiveTarget(CANInstance *can)
{
    if (can->rx_len != 8) return;
    const uint8_t *p = can->rx_buff;
    float yaw;
    memcpy(&yaw, p, 4);
    uint16_t seq = p[4] | ((uint16_t)p[5] << 8);
    uint32_t now = HAL_GetTick();
    uint8_t valid = p[7] == 1 && (p[6] == 1 || p[6] == 2) && fabsf(yaw) <= 3.142f;
    if (valid && vision_yaw_rx.valid && now - vision_yaw_rx.tick < VISION_TIMEOUT_MS &&
        (int16_t)(seq - vision_yaw_rx.seq) <= 0) return;
    vision_yaw_rx = (VisionYaw){yaw, now, seq, valid};
}

void VisionTargetRxInit(void)
{
    CAN_Init_Config_s cfg = {.can_handle = &hcan1, .rx_id = VISION_CAN_ID, .tx_id = 0x318u,
                             .can_module_callback = ReceiveTarget};
    CANRegister(&cfg);
}

uint8_t VisionYawTarget(float feedback, float *target)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    VisionYaw s = vision_yaw_rx;
    __set_PRIMASK(mask);
    if (!s.valid || HAL_GetTick() - s.tick >= VISION_TIMEOUT_MS || !yaw_angle_source ||
        !gimbal_imu_online || !isfinite(feedback) || !isfinite(yaw_imu_angle)) return 0;
    // 视觉与原始 IMU 同零点，台架反馈另有编码器对齐偏移。
    *target = feedback + WrapPi(s.yaw - yaw_imu_angle);
    return 1;
}
#endif
