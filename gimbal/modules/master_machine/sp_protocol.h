#pragma once
#include <stdint.h>

#define SP_TIMEOUT_MS 80u // 沿用 FF 的视觉失联窗口
#pragma pack(push, 1)
typedef struct {
    uint8_t head[2], mode;
    float q[4], yaw, yaw_vel, pitch, pitch_vel, bullet_speed;
    uint16_t bullet_count, crc16;
} SPFeedback;
typedef struct {
    uint8_t head[2], mode;
    float yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc;
    uint16_t crc16;
} SPTarget;
#pragma pack(pop)
typedef struct {
    SPTarget target;
    uint32_t tick, count;
} SPSnapshot;

extern volatile uint8_t sp_aim_request; // 默认 0，1 请求上位机自瞄，不授权电机
extern volatile float sp_bullet_speed; // 默认 20 m/s，沿用 FF 无测速时的占位值
void SPProtocolInit(void);
void SPProtocolSend(const float q[4], float yaw, float yaw_rate, float pitch, float pitch_rate);
uint8_t SPProtocolGetSnapshot(SPSnapshot *out);
