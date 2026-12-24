#pragma once
#include <stdint.h>

// 鼠标 Yaw 台架接收（仅 GIMBAL_BENCH）：接收云台板 CAN1 0x31B 的累计目标角与激活位，
// 按序号/累计差入账到本地余量池，在 Yaw 500 Hz 环内按 tau 释放并积分进 yaw_target_angle。
extern volatile float mouse_yaw_max_rate; // 默认 6.0 rad/s，Yaw 目标角速度上限（环上限 yaw_speed_max=8）
extern volatile float mouse_yaw_tau_s;    // 默认 0.012 s，Yaw 余量池释放时间常数
extern volatile float mouse_yaw_rem_max;  // 默认 1.0 rad，Yaw 余量池绝对值上限（防猛甩积压）
extern volatile float mouse_yaw_rem_angle;// 观测：当前未释放的 Yaw 角度余账，rad

void MouseYawRxInit(void);
// 鼠标 Yaw 跨板源当前是否有效（新鲜且云台左使能+右下拨置位），供底盘门控免 EP bench_enable。
uint8_t MouseYawLinkActive(void);
// 500 Hz（dt=0.002 s）在 YawTestUpdate 内调用，返回本拍目标角增量（rad），*active 表示鼠标源是否接管。
float MouseYawRxStep(float dt, uint8_t run, uint8_t *active);
