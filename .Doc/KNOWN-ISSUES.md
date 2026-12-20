# C 板双板已知问题

## C-01

**过期处理已实现，待实板验证。** 见 [ChassisCommandReceive](../chassis/application/chassis/chassis_command.c)。未收首包或 10 个守护周期未刷新直接零力。

[RobotCMDTask](../gimbal/application/cmd/robot_cmd.c#L525) 已有云台板发送分支。[ChassisInit](../chassis/application/chassis/chassis.c#L396) 注册 CAN1 接收实例，[ChassisTask](../chassis/application/chassis/chassis.c#L895) 有完整新包时读取指令。单板保留本地订阅。

关闭条件为双板实测发送值与接收值一致，能区分未收到、过期和有效指令，并确认单板路径仍可用。

[单板历史问题](../chassis/.Doc/KNOWN-ISSUES.md)保留在副本中，尚未逐条复核适用性。

## C-02

双板当前不创建 UI 线程。以下为历史风险，重新启用前需复核。普通模式下 [StartUITASK](../chassis/application/robot_task.h#L186) 调用 [MyUIInit](../chassis/modules/referee/referee_task.c#L62)，先解引用 referee_recv_info 再检查 init_flag。两份 ELF 均含 MyUIInit，未见负责给指针赋值的 UITaskInit 调用。需核对未启用裁判系统时的任务创建和指针检查。尚未实测，不能断言一定发生故障。

## C-03

[RobotInit](../chassis/application/robot.c#L42) 双板均未调用 GimbalInit，Pitch 归云台、Yaw 归底盘，均待启用。其通信实例服务于其他消息，不能替代 C-01 的底盘指令接收。底盘仍初始化电机并产生 CAN 流量。两板均依赖板载 BMI088，底盘在调度前进入 [INS_Init](../chassis/modules/imu/ins_task.c#L89)，初始化失败会重试。待核实台架所需外设和任务归属。

## C-04

DM 和 HT 创建线程时在 5 字节数组上反复追加编号，第三个实例开始越界。2026-12-15 已回退修复，风险重新存在。当前底盘注册四个 DM，未发现 HT 注册。单板工程另待处理。

## C-05

**源码已同步，实车待核对。** 拆装后旧标定曾导致左腿解算约 0.05 m。两板已采用 12 月 16 日晚重标及 17 日修正，临时值 3.38713 rad 已作废。左右腿 α 加数分别为 +1.946381、+2.379356 rad，含前移 3° 修正。β 加数分别为 +1.931411、−3.112840 rad。上板后先在零力状态对照实际姿态核对双腿。

## 修改记录

- 2026-12-14 · Codex 登记 C-01，尚未修复或实测。

- 2026-12-14 · Codex 分板编译后静态核对，C-01 未关闭，新增 C-02、C-03。

- 2026-12-14 · Codex 更新 C-01，反馈与异常处理按用户要求后续讨论。

- 2026-12-14 · Codex 按用户授权用 DAP 烧录云台、ST-Link 烧录底盘。两板构建及 OpenOCD 校验通过，Flash 与 BIN 逐字节一致。双探针并发读取 RTOS 计数均递增。两端 CAN1 ESR=0x00800033（ACK 错误），BTR=0x00290002。云台 0x312 待发送，底盘接收快照为零，采样时 rc_online=0。待确认两板 CAN1 物理连接后复测。

- 2026-12-14 · Codex 在用户确认接线后用 DAP 和 ST-Link 并发只读复测。两端 CAN1 ESR 均为 0，3 组静态指令每组 33 字节完全一致。rc_online=0，动态跟随未测。未复位、烧录或改固件。

- 2026-12-14 · Codex 记录用户确认云台板到底盘板的 CAN1 单向通信已通。此前双探针只读采样 55 组时摇杆变化，SW0、SW3 均为上档，速度指令为零，收发快照一致。尚未独立采集动态曲线，反馈与异常处理暂缓。

- 2026-12-14 · Codex 修复双板两份 modules/motor/DMmotor/dmmotor.c 和 HTmotor/HT04.c 的任务名拼接越界。两板 scripts/project.ps1 -Action build 通过，主机模拟 DM、HT 各 0～4 个实例共 10 例通过。未启用 HT，未烧录、未实测。

- 2026-12-15 · Codex 按用户要求仅回退双板 DM、HT 任务创建改动，C-04 重新打开。用户报告仅单侧髋关节受控，原因未定。两板编译通过，未烧录、未复位、未实测。
- 2026-12-16 Codex 更新 C-05，单板已重标，双板适用性待核对。

- 2026-12-16 · Codex C-01 已离线测试，C-02、C-03 暂停未配套初始化。

2026-12-17 · Codex 在双板 `c189ea5` 上同步单板 `47204cd` 工作区的 V15 无云台过渡参数。C-05 保留至实车核验。
