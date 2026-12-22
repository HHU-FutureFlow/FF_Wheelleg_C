#pragma once
#include "recovery_path.h"

#include "../chassis/chassis_ground.h"
typedef struct {
    uint32_t rx_count, missed, age_ms, sequence, restarts;
    uint8_t online, compatible, rc_online, sw0; // 0 未知，1 上，2 下
} RecoveryLink;
extern volatile RecoveryLink rec_link;
extern volatile uint8_t rec_can_online; // 完整 CAN 指令看门狗，独立于台架版本
extern volatile uint8_t rec_joint_online[4], rec_joint_status[4], rec_output_enabled;
extern volatile uint32_t rec_imu_tick;
void RecoveryTestInit(void);
void RecoveryTestUpdate(uint32_t now);
