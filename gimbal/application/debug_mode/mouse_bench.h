#pragma once
#include <stdint.h>
#include "remote_control.h"

// 鼠标键鼠手感台架（仅 GIMBAL_BENCH）：把每帧鼠标位移增量换算为目标角余账，
// 在两轴各自 500 Hz 控制环内按指数时间常数释放，积分进原目标角。
// 拨杆逻辑（台架专用）：左拨杆 switch_left = 使能（先上拨一次解锁，再下/中拨使能，上拨停止）；
// 右拨杆 switch_right = 模式（上自瞄、中摇杆、下鼠标）。无需 EP 写门控。
extern volatile uint8_t mouse_bench_enable;      // 默认 1：鼠标源总开关（一般不用动；写 0 临时禁用鼠标）
extern volatile float mouse_yaw_rad_per_count;   // 默认 0.0015 rad/count，Yaw 灵敏度（UNTESTED 初值）
extern volatile float mouse_pitch_rad_per_count; // 默认 0.0015 rad/count，Pitch 灵敏度（UNTESTED 初值）
extern volatile int8_t mouse_yaw_dir;            // 默认 1，Yaw 方向（EP 改 ±1 翻转）
extern volatile int8_t mouse_pitch_dir;          // 默认 +1（定稿反转后方向，EP 改 -1 可翻回旧向）
extern volatile float mouse_pitch_max_rate;      // 默认 3.0 rad/s（定稿），Pitch 目标角速度上限
extern volatile float mouse_pitch_tau_s;         // 默认 0.012 s，Pitch 余量池释放时间常数
extern volatile float mouse_pitch_rem_max;       // 默认 0.3 rad（定稿），Pitch 余量池绝对值上限
extern volatile float mouse_pitch_rem_angle;     // 观测：当前未释放的 Pitch 角度余账，rad
extern volatile uint8_t mouse_sw_ready;          // 观测：当前左使能+右下拨条件是否就绪（1 可响应鼠标）
extern volatile uint32_t mouse_can_tx_drops;     // 观测：0x31B 邮箱忙/未发出计数

void MouseBenchInit(void);
// 200 Hz 在 RobotCMDTask 内、RemoteControlRead 之后调用，rc 为本次刚消费出的快照。
void MouseBenchUpdate(const RC_ctrl_t *rc, uint8_t online, float yaw_rate, float pitch_rate);
// 本地摇杆或鼠标是否接管 Pitch。
uint8_t MouseBenchPitchActive(void);
// 500 Hz（dt=0.002 s）在 Pitch 环内调用，返回本拍应叠加到目标角的角度增量（rad），*active 表示鼠标源是否接管。
float MouseBenchPitchStep(float dt, uint8_t run, uint8_t *active);
