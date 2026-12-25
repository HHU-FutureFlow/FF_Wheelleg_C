# C 板双板改动记录

## 2026-12-14

- 从单板 `47204cd` 建立 chassis、gimbal 两份副本。创建时每份核对 575 个文件，两份单板配置构建通过。详见[当日日志](../../ten-dimensional-legg/.agents/memory/codex/2026-12-14.md)。
- 确定遥控与整车指令生成归云台板，平衡任务归底盘板。建立[迁移清单](../双板迁移待办.md)。
- Codex 新增[规则入口](../AGENTS.md)、Trae 导航、[状态](STATUS.md)、[已知问题](KNOWN-ISSUES.md)、[待办入口](TODO.md)与本记录。保留两板单板资料，未修改固件，工程地图暂缓。
- Codex 修改两板 application/robot_def.h 第 68–70 行，分别启用 CHASSIS_BOARD 和 GIMBAL_BOARD。两板 scripts/project.ps1 -Action build 通过。ELF 中底盘含 StartCHASSISTASK，云台含 RobotCMDTask。未修改通信和初始化逻辑，未烧录。
- 2026-12-14 · Codex 修改 chassis/application/chassis/chassis.c，底盘 CAN1 接收 0x312，保留单板订阅。两板 scripts/project.ps1 -Action build 通过（云台无增量），ONE_BOARD 的 chassis.c 临时编译通过。主机用模拟 CAN 和实际 CANComm、CRC8 验证 33 字节载荷分 5 帧，900 个正常包还原，100 个损坏包拒收。未烧录、未连接探针。

- 2026-12-14 · Codex 修复双板两份 modules/motor/DMmotor/dmmotor.c 和 HTmotor/HT04.c 的任务名拼接越界。两板 scripts/project.ps1 -Action build 通过，主机模拟 DM、HT 各 0～4 个实例共 10 例通过。未启用 HT，未烧录、未实测。

- 2026-12-15 · Codex 按用户要求仅回退双板 DM、HT 任务创建改动，C-04 重新打开。用户报告仅单侧髋关节受控，原因未定。两板编译通过，未烧录、未复位、未实测。

- 2026-12-16 · Codex C 板双板基于 47204cd，独立仓库无提交。SBUS 指令 33 字节，底盘首包前及 CAN1 指令超时直接六电机零力，不收腿。守护 10 拍约 100 ms，恢复首包同步触阶计数，沿用原运行及反馈条件。双板普通构建通过，tests/test_command.py 主机 1013 组比对、CRC、断联恢复及六电机停止和清零桩测试通过。未烧录、未实测，C-04、C-05 保留，地图按约暂缓。 UI 和云台轴任务均未启用，未动标定及控制算法。

## 2026-12-17

2026-12-17 · Codex 在双板 `c189ea5` 上同步单板 `47204cd` 工作区的 V15 无云台过渡参数。左右腿 α 加数分别为 +1.946381、+2.379356 rad，含前移 3° 修正。β 加数分别为 +1.931411、−3.112840 rad。轮距 434 mm，25 cm 档共用偏置 −0.069 rad，折叠判据 0.145 m 和 0.90 rad。六档 LQR 与 LESO 表来自同一版单板源码。两板普通构建通过，主机 1013 组指令比对及 CRC、超时、重连测试通过。未烧录，双板实车效果待验证。

- 2026-12-20 · Codex 基于 2351d4b 的未提交工作区。两板正式、两板云台台架和底盘单独台架均已构建。38 字节协议主机 1018 组及 CRC、超时、重连通过。两轴标定锁未解除，未烧录、未实测。 左手底盘、右手云台，DM 量程分实例，实验与正式固件隔离。

## 2026-12-26

- 2026-12-26 · 以新轮腿架构（FF_Wheelleg_C-main (4)）为底全量迁移双板 chassis+gimbal：覆盖 application/modules/bsp/tests/docs/构建脚本（保留 .vscode、build、Drivers、Middlewares）。原云台 yaw ESO-LQR（yaw_eso/yaw_lqr/yaw_ctrl/yaw_bias）与台阶对正（chassis_step_align）模块从迁移前备份恢复到 chassis（CMake GLOB 自动纳入编译）。chassis gimbal_yaw.c 新增运行时开关 yaw_ctrl_use_eso_lqr（0=新架构角度PID+速度PID+前馈+LESO，默认；1=ESO-LQR 控制律，参考角速度/角加速度由目标角数值微分），两控制律并存，默认路径行为不变。底盘 host 控制测试恢复 StepAlign 单测；tests/test_gimbal_control.py 补 ESO-LQR 切换冒烟检查并编译 yaw_* 模块。验证：chassis/gimbal 正式与台架（bench-gimbal、bench-debug）构建通过；两板 tests/run_control_tests.py 与 tests/*.py 主机测试通过。未烧录、未实测。

- 2026-12-26 · 新增摩擦轮 N630 电调模块 chassis/application/shoot/shoot_friction.c/.h（参考 Omni-main 主板侧 N630 用法）：两个 N630 电调实例（CAN2，VESC ID 1/2），主板侧速度环由 N630MotorControl 跑、经 VESC CAN SET_CURRENT/STATUS 与电调交互；提供 ShootFrictionInit / Update / SetTargetErpm(LR) / SetTargetRpm / Enable / Stop 与回读镜像。robot_def.h 新增编译开关 SHOOT_FRICTION_ENABLE（默认 0），robot.c 初始化、motor_task.c 每拍 ShootFrictionUpdate + N630MotorControl 已接好；shoot.md 补说明。chassis 正式（开关 0/1 各一次）与 bench-gimbal 构建通过，主机测试通过。未烧录。

- 2026-12-26 · 修正上一条：摩擦轮 N630 模块按 Omni-main **云台** shoot.c 内容重做并移到 **云台板** gimbal/application/shoot/shoot_friction.c/.h（底盘板那版已移除、chassis robot.c/robot_def.h/motor_task.c/shoot.md 已还原）。云台板：订阅 shoot_cmd、发布 shoot_feed；shoot_mode=SHOOT_OFF 急停、FRICTION_ON 按 bullet_speed 选 FRICTION_SPEED_REF_15/18/30（robot_def.h，机械 deg/s），带 fric_speed_ovr_en/ovr_dps 在线覆盖与 dbg_fric_* 镜像；两个 N630 实例挂在云台 CAN1、VESC ID 左1/右2；robot_def.h 增 SHOOT_FRICTION_ENABLE（默认 0），gimbal robot.c 接 Init/Task，gimbal motor_task.c 常调用 N630MotorControl。gimbal 正式（开关 0/1 各一次）与 chassis 正式构建通过，主机测试通过。未烧录。
