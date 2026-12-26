#ifndef SHOOT_FRICTION_H
#define SHOOT_FRICTION_H

#include <stdint.h>

/* ===== 摩擦轮（发射机构）N630 电调控制 —— 云台板 =====
 * 移植自 Omni-main 云台 application/shoot/shoot.c 的摩擦轮部分：
 *   - ShootFrictionTask：订阅 shoot_cmd → 按 shoot_mode / friction_mode / bullet_speed 选目标转速
 *   - 在线转速覆盖通道 fric_speed_ovr_en / fric_speed_ovr_dps（EP 可改写，免重编译调弹速）
 *   - dbg_fric_* 观测变量
 * 电机改为两个 N630 电调（VESC 固件，CAN1，VESC ID 左=1、右=2）：
 *   主板自己跑速度环（N630MotorControl），经 VESC CAN 协议 SET_CURRENT（扩展帧 命令 1）
 *   发电流给电调；STATUS（命令 9）回传 ERPM 作速度反馈。
 * 编译开关：robot_def.h 的 SHOOT_FRICTION_ENABLE（默认 0）；弹速档位宏 FRICTION_SPEED_REF_15/18/30。 */

/* 初始化：两个 N630 实例（CAN1，VESC ID 1/2）+ 订阅 shoot_cmd / 发布 shoot_feed */
void ShootFrictionInit(void);

/* RobotTask（云台板，200 Hz）里每拍调用：读 shoot_cmd、按档位/覆盖值下发目标、刷新 dbg */
void ShootFrictionTask(void);

/* 直接设目标（调试/后续指令对接）：
 * mech_dps : 电机轴机械角速度 deg/s（与 Omni 的 FRICTION_SPEED_REF_* 单位一致）
 * erpm     : 电转速 ERPM = 机械 RPM × 极对数(7)（左右反向对转，右轮自动取负） */
void ShootFrictionSetTargetMechDps(float mech_dps);
void ShootFrictionSetTargetErpm(float erpm);
void ShootFrictionSetTargetErpmLR(float left_erpm, float right_erpm);

/* 使能 / 停止（停止会把目标清零并撤掉输出力矩） */
void ShootFrictionEnable(void);
void ShootFrictionStop(void);

/* Omni 云台式在线转速覆盖：fric_speed_ovr_en=1 后 ShootFrictionTask 用 ovr_dps
 * （电机轴 deg/s，两侧同号同值）覆盖弹速档位目标；=0 恢复宏目标。 */
extern volatile uint8_t fric_speed_ovr_en;
extern volatile float fric_speed_ovr_dps;
extern volatile float dbg_fric_speed_ovr_applied; /* 实际生效的覆盖转速，0=未覆盖 */

/* 观测镜像（EP 可看）：机械 deg/s、电流计数值（与 C620 同尺度 16384=20A） */
extern volatile float dbg_fric_l_speed, dbg_fric_r_speed; /* 摩擦轮实测转速（机械 deg/s） */
extern volatile float dbg_fric_l_ref, dbg_fric_r_ref;     /* 摩擦轮目标转速（机械 deg/s） */
extern volatile float dbg_fric_l_cur, dbg_fric_r_cur;     /* 实测电流（反馈 real_current） */
extern volatile float dbg_fric_l_out, dbg_fric_r_out;     /* 速度环输出（下发电流给定） */

#endif // SHOOT_FRICTION_H
