#pragma once
#include <stdint.h>

// 世界系竖直向下为零，向后为负。长度 m，角度 rad，周期 1 ms。
#define REC_HEIGHT 0.106f
#define REC_LONG 0.380f
#define REC_RELEASE_TOL 0.020f // 370→360 mm，12-22 记录左腿最大 368.42 mm
#define REC_EXTEND_RATE 0.200f // 反向轨迹腿长速度上限 m/s
#define REC_DT 0.001f
#define REC_UP 0xA1u
#define REC_DOWN 0xA2u

typedef enum { WAIT_ARM, PARKED, PLAN, RETRACT, HOLD, PARK_RELEASE = 6, FAULT } RecoveryState;
typedef enum { OK_REC, LINK_LOST_REC, JOINT_OFFLINE, JOINT_ERROR, IMU_ERROR,
               BAD_POSE, BAD_PLAN, BAD_OUTPUT = 10 } RecoveryFault;
typedef struct { float l, a, v, w; } RecoveryLeg;
typedef struct { float l, a; } RecoveryRef;
extern volatile float rec_ground_gap;    // 最大退让 5 mm，启动时采样
extern volatile float rec_max_omega;     // 6.2 rad/s
extern volatile float rec_max_vlen;      // 0.60 m/s

extern volatile RecoveryState rec_state;
extern volatile RecoveryFault rec_fault;
extern volatile float rec_progress, rec_ground_gap_l, rec_ground_gap_r;
extern volatile uint32_t rec_state_ms, rec_total_ms;

extern volatile float rec_cut_angle[2]; // 实际进入地面包络参考的角度，未切入为 NaN
extern volatile uint8_t rec_path_phase[2]; // 0 自由，1 切入，2 沿包络

extern RecoveryRef rec_target[2];
// Start 从实测位形起步。Advance 每毫秒调用一次，返回参考收完或双侧实测已释放。
int RecoveryPath_Start(RecoveryState phase, uint32_t now, const RecoveryLeg m[2]);
int RecoveryPath_Advance(uint32_t now, const RecoveryLeg m[2]);
// 仅返回 1 时允许四关节闭环。零力、故障均返回 0。
int RecoveryStep(uint32_t now, uint8_t sw, RecoveryFault fault, const RecoveryLeg leg[2]);
void RecoveryFail(RecoveryFault fault);
