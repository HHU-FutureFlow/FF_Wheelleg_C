#ifndef FRICTION_C620_H
#define FRICTION_C620_H

#include <stdint.h>

/* ===== 摩擦轮（发射机构）C620 电调控制 —— 云台板 =====
 * 速度环与在线覆盖逻辑照抄 shoot_friction.c（N630/VESC 版），只把通信换成 DJI C620 标准 CAN 协议：
 *   - 用工程自带 DJIMotorInit 注册 M3508 实例（motor_type = M3508），
 *     由 DJIMotorControl()（MotorControlTask，1 kHz）跑速度环：CAN1 的 0x200 帧（ID 1~4）发电流指令，
 *     反馈 0x200+ID 回传转速/电流/温度。
 *   - 三档弹速目标（FRICTION_SPEED_REF_15/18/30）、在线覆盖通道、dbg 镜像与 N630 版同名同义。
 * 编译开关：robot_def.h 的 FRICTION_C620_ENABLE（默认 1）。 */

/* 初始化：按 ID 注册 M3508（CAN1，C620 ID 左 1 / 右 4）+ 订阅 shoot_cmd / 发布 shoot_feed */
void FrictionC620Init(void);

/* RobotTask（云台板，200 Hz）里每拍调用：读 shoot_cmd、按档位/覆盖值下发目标、刷新 dbg */
void FrictionC620Task(void);

/* 直接设目标（调试/后续指令对接）：
 * dps : 电机转子机械角速度 deg/s（= rpm × 6，与 DJI 反馈 speed_aps 同单位）
 *       （左右反向对转，右轮自动取负） */
void FrictionC620SetTargetDps(float dps);
void FrictionC620SetTargetDpsLR(float left_dps, float right_dps);

/* 使能 / 停止（停止会把目标清零并由 DJIMotorControl 输出零电流） */
void FrictionC620Enable(void);
void FrictionC620Stop(void);

/* 在线转速覆盖通道：fric_speed_ovr_en=1 后 Task 用 ovr_dps（电机轴 deg/s）覆盖弹速档位目标 */
extern volatile uint8_t fric_speed_ovr_en;
extern volatile float fric_speed_ovr_dps;
extern volatile float dbg_fric_speed_ovr_applied; /* 实际生效的覆盖转速，0=未覆盖 */

/* 观测镜像（EP 可看）：机械 deg/s、电流计数值（C620 尺度 16384=20A） */
extern volatile float dbg_fric_l_speed, dbg_fric_r_speed; /* 摩擦轮实测转速（机械 deg/s） */
extern volatile float dbg_fric_l_ref, dbg_fric_r_ref;     /* 摩擦轮目标转速（机械 deg/s） */
extern volatile float dbg_fric_l_cur, dbg_fric_r_cur;     /* 实测电流（反馈 real_current） */
extern volatile float dbg_fric_l_out, dbg_fric_r_out;     /* 速度环输出（下发电流给定） */

#endif // FRICTION_C620_H
