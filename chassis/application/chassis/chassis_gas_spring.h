#pragma once
#include <stdint.h>

typedef enum { GAS_LEFT, GAS_RIGHT } GasSpringSide;

typedef struct {
    float length_m, velocity_mps;
    float transmission_ratio, compression_speed_mps;
    float static_force_n, hysteresis_force_n, total_force_n;
    float target_force_n, motor_force_n;
    uint8_t valid, endpoint;
} GasSpringDebug;

extern volatile GasSpringDebug gas_dbg[2];
/* 普通固件默认启用，零力时才能切换。总开关同时控制 GRF 和电机路径。 */
extern volatile uint8_t gas_model_enable;
extern volatile uint8_t gas_static_enable, gas_hyst_enable;

/* 每侧每拍调用一次，返回包含滞回的物理轴向力，单位 N。 */
float GasSpring_Estimate(GasSpringSide side, float length_m, float velocity_mps);
/* 使用当拍估计，从目标轴向力中扣除选中的补偿项。 */
float GasSpring_Command(GasSpringSide side, float target_n, uint8_t enabled);
