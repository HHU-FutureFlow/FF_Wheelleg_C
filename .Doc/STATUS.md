# C 板双板工程状态

2026-12-23 · 当前基线 `ebb057a`（分支 `KazeYamu`，经 PR #5 合入 `main`）。两板正式固件已接入云台 IMU 双环与前馈/LESO（`cb9f741`）及 DT7 键鼠默认链路（`ebb057a`），已上车运行，基本键鼠控制逻辑经用户实测通过；视觉趴地台架仅 bench/debug_mode 生效、未上车实测。见[正式接入和操作](正式整机云台接入方案.md)、[台架手册](云台调试手册.md)和[Agent 手册](云台调试-Agent.md)。

| 项目 | 已确认 | 还需验证 |
| --- | --- | --- |
| [DT7 键鼠框架](DT7键鼠控制框架.md) | `ebb057a` 已提交，云台发意图、底盘解算，双板默认 DBUS，保留 SBUS 编译覆盖；2026-12-23 用户实车反馈基本逻辑通过、整车可正常响应控制 | Yaw/Pitch 鼠标跟随灵敏度与速度偏低、A/D 转向回正、速度与腿长档数值待调；正式电机参数为 `const` 不可 EP 在线写，在线调参改造方案待用户确认 |
| [趴地视觉台架](视觉趴地台架.md) | `ebb057a` 已提交，接入 SP 和 CAN1 0x317；仅 `GIMBAL_BENCH`/`WHEELLEG_DEBUG_MODE` 编译生效，干净导出验证正式 ELF 不含视觉符号、六种构建通过 | `fcf6e59` 工作区已接入 0x319 Yaw 双前馈，双板台架及正式构建、十组主机测试通过。用户烧录后 EP 核实同序号前馈，3 N·m 在线整定，60 s 达标率 95.59%，P95 0.5732°。台架默认值已固化，待烧录复测 |
| 正式起立与停车 | `549c800` 工作区接入[贴地轨迹与低位接管](../chassis/application/chassis/chassis.md)，原偏置不变。七构建、九组主机测试及 ELF/BIN 核对通过 | 未烧录，待验实际导轮支撑、接管偏移和通信 C-07/C-08 |
| 收腿停车台架 | 基于 `549c800` 工作区，[双板 bench-recovery](收腿停车台架.md) 由 SW0 启停，底盘 DAP 观察。已取消跟踪冻结、驻留和动作超时，新版未实测 | 未烧录，待验贴地、同步、锁定和缓释。C-07 仍待平衡接管测试 |
| Yaw 同零点绘图 | `4248d3e` 工作区，底盘 bench-gimbal 已烧录校验，EP 静止对齐有效 | 带载跟踪与掉线实测 |
| Pitch 台架 | 基于 `4248d3e`，默认 −Roll、−Gyro[1] 双环，机械保护仍取电机。已固化 12 月 22 日参数，默认撤力且波形关闭。两版构建和主机测试通过 | 旧版在线整定 3 s 方波误差小于 0.5° 时间占比 79.56%，未达 80%。新固件待复测 |
| 正式云台 | IMU 双环参数与框架已接入正式固件（`cb9f741`）并随 DT7 联调上车运行；右拨杆上见过后中/下使能回正，限矩 Yaw 3 / Pitch 2 N·m（低于台架默认 7 N·m） | 用户反馈鼠标 Yaw/Pitch 跟随灵敏度与速度均偏低（疑与 ±1 rad/s 输入限速、5 ms 脉冲积分及限矩有关）；机械制动、起立稳像与 C-06 继续观察 |
| IMU 观测 | 正式和台架均用 CAN1 0x315。Yaw 32 Hz 低通，正式版 20 ms 超时撤力。Pitch 本地 10 ms 有效期。台架可独立切源 | 实测启动校准、任务周期、总线竞争和失联恢复见 [C-06](KNOWN-ISSUES.md#c-06) |
| Yaw 定位 | 基于 `6a2a8b1`，正式和台架支持偏角、连续角、上电净圈数，正反向主机测试通过 | 实机冷启动及跨量程重连见 C-06 |
| 云台台架 | 85c3aae 工作区底盘 bench-gimbal 固化 ±0.10 rad、8 Hz 调参结果，已编译未烧录。上电波形和出力均关闭，默认限矩 7 N·m，复现验收时设置为 3 N·m | [C-06](KNOWN-ISSUES.md#c-06) 继续核对带载响应及重连 |
| 工程基线 | 来自单板提交 `47204cd`。创建时两份独立编译通过，BIN 哈希一致 | 动态曲线与回中记录 |
| 指令与消息 | [单向接收](KNOWN-ISSUES.md#c-01)已编译，主机分包及 CRC 测试通过 | 反馈内容、实板断联与恢复 |
| 任务分工 | 已确定遥控接云台板，由云台板 RobotCMD 生成指令，底盘独立运行 1 kHz 平衡任务 | ELF 已核对指令及平衡任务归属，待核对 UI 和实测周期 |
| V15 参数 | 轮距 434 mm，25 cm 档共用偏置 −0.069 rad，折叠判据 0.145 m 和 0.90 rad。底盘八档 K 使用带电 14.8 kg 估算版，100/125 mm 新 LESO 与原六档历史表共用索引。用户反馈平衡和 s 跟随良好，[起立后退](KNOWN-ISSUES.md#c-07)待处理。 | 核验左右腿解算、折叠判定和闭环静差 |
| 气弹簧与摩擦 | 补偿默认开启，GRF 加回弹簧力，摩擦表可在线整定。主机模型及两板构建通过 | 零力核对 C-05，验证受力、接地与直接撤力回弹。起立、停车流程未改 |
| 电机线程 | DM 独立任务名与 5 实例已测，HT 未动 | 确认实车固件版本及 C-05 标定 |
| 鼠标手感台架（余量池） | 仅 `bench-gimbal`：云台板按新 DBUS 帧序号消费位移增量，灵敏度换算后走余量池在各轴 2 ms 环内释放；Yaw 经空闲 CAN1 `0x31B` 发累计目标角（防重不丢），Pitch 本板释放；`TEST_REMOTE` 接入原角度积分与双环，电机参数/框架未动，全部鼠标参数 `volatile`。免 EP 门控直控：左拨杆 `switch_left` 先上后下使能（上拨停），右拨杆 `switch_right` 下拨进鼠标控制（离开下拨退出撤力）；`mouse_bench_enable` 默认 1 | 双板台架编译、`test_mouse_bench.py` 等主机测试和 ELF 符号核对通过；未烧录、未实机调参，手感参数待定稿后再移植正式版 |
| Yaw 上电回正与零点（台架） | 仅 `bench-gimbal`：IMU 仍为闭环反馈；云台 INS 输出层加 `ins_yaw_offset_deg`（不动内部 EKF 四元数与 Roll/Pitch），上电/重触发统一执行一次性完整回正：先驱动电机限速回编码器零位 `yaw_relative_angle≈0`（`S_TURN=2`），再经 CAN1 `0x31D` 装载窗口写 `ins_yaw_offset_deg` 把 IMU yaw 零点重定位到当前编码器偏角（`S_ALIGN=1`），完成后进 `S_DONE=3` 彻底交还正常控制；EP `yaw_home_trigger` 与预留键沿重触发同样重跑完整流程（含重写偏置）；超时/反馈丢失置 `yaw_home_fault=1`（仅观测）、撤力打断保留原 fault，均放弃本次回正交还正常控制，已删除 0.25 rad 反增保护与 `S_FAULT(4)` 常驻撤力锁死（状态 4 保留不再进入）；上电自动回正时 Pitch 同步回正到 IMU 水平 0 rad 并保持出力直到鼠标或 `bench_enable` 接管（`gimbal_pitch.c` `PitchHomeBenchGate`，`pitch_home_*` 参数） | 新逻辑 `chassis` 台架编译、`test_yaw_home.py` 及相关主机测试通过（随本 PR 提交，编译与主机测试通过，未烧录验证新流程）。注意 DBUS 16 位键掩码无 J 键，实体键掩码暂留 0（用户决定键位暂时待定，留待后续统一键位设计一起处理） |
| 工程地图 | 双板工程地图已按源码基线 `3663836` 核验并增量更新至 revision 4（projectId `project_28be9f8b-07fa-4269-9809-49f4c2e95769`，14 视图 / 132 节点 / 125 连线，`validate` 零警告）；离线页（已集中存放于 `engineering-map/双板工程地图.html`）重建为终末地工业控制台风格并与 graph JSON 同源生成（含真实行号源码摘录、6 条 CAN 帧字段/条件/两版对比、D 与信息层级分离）；Playwright 39/39 通过。详见[工程地图交付与核验](../engineering-map/工程地图交付与核验.md) | 地图结论均为源码静态核验（本轮未连 EP、未烧录、未上车实测）；实机 CAN 周期/负载/超时恢复仍需结合下方通信与实车验证项上板核对 |

下一步见[双板迁移待办](../双板迁移待办.md)。[原单板状态快照](../chassis/.Doc/STATUS.md)仅作历史参考。

## 修改记录

- 2026-12-14 · Codex 建立双板状态基线，区分决策、历史构建和待验证项。新目录尚无独立提交。

- 2026-12-14 · Codex 分板构建通过，底盘 BIN 142068 字节，云台 BIN 94932 字节。上板前见 [C-02](KNOWN-ISSUES.md#c-02) 和 [C-03](KNOWN-ISSUES.md#c-03)。

- 2026-12-14 · Codex 接入 CAN1 单向指令，C-01 待实板验证。当前本地仓库无提交。

- 2026-12-14 · Codex 按用户授权用 DAP 烧录云台、ST-Link 烧录底盘。两板构建及 OpenOCD 校验通过，Flash 与 BIN 逐字节一致。双探针并发读取 RTOS 计数均递增。两端 CAN1 ESR=0x00800033（ACK 错误），BTR=0x00290002。云台 0x312 待发送，底盘接收快照为零，采样时 rc_online=0。待确认两板 CAN1 物理连接后复测。

- 2026-12-14 · Codex 在用户确认接线后用 DAP 和 ST-Link 并发只读复测。两端 CAN1 ESR 均为 0，3 组静态指令每组 33 字节完全一致。rc_online=0，动态跟随未测。未复位、烧录或改固件。

- 2026-12-14 · Codex 记录用户确认云台板到底盘板的 CAN1 单向通信已通。此前双探针只读采样 55 组时摇杆变化，SW0、SW3 均为上档，速度指令为零，收发快照一致。尚未独立采集动态曲线，反馈与异常处理暂缓。

- 2026-12-14 · Codex 修复双板两份 modules/motor/DMmotor/dmmotor.c 和 HTmotor/HT04.c 的任务名拼接越界。两板 scripts/project.ps1 -Action build 通过，主机模拟 DM、HT 各 0～4 个实例共 10 例通过。未启用 HT，未烧录、未实测。

- 2026-12-15 · Codex 按用户要求仅回退双板 DM、HT 任务创建改动，C-04 重新打开。用户报告仅单侧髋关节受控，原因未定。两板编译通过，未烧录、未复位、未实测。

- 2026-12-16 · Codex C 板双板基于 47204cd，独立仓库无提交。SBUS 指令 33 字节，底盘首包前及 CAN1 指令超时直接六电机零力，不收腿。守护 10 拍约 100 ms，恢复首包同步触阶计数，沿用原运行及反馈条件。双板普通构建通过，tests/test_command.py 主机 1013 组比对、CRC、断联恢复及六电机停止和清零桩测试通过。未烧录、未实测，C-04、C-05 保留，地图按约暂缓。

2026-12-17 · Codex 在双板 `c189ea5` 上同步单板 `47204cd` 工作区的 V15 无云台过渡参数。
- 2026-12-19 · Codex 在 c189ea5 工作区同步单板 47204cd 工作区气弹簧与摩擦参数，沿用双板起立和停车。未烧录。

- 2026-12-20 · Codex 基于 2351d4b 移植云台 Pitch，默认关闭，未提交。普通云台固件构建、ELF 符号、1013 组指令和 CRC/超时/重连、Pitch 门控及双向刹车主机桩检查通过。未烧录。CAN2 ID 7、DM4310 量程、零点及周期待实测，Yaw 留给用户。

- 2026-12-20 · Codex 基于 2351d4b 的未提交工作区。两板正式、两板云台台架和底盘单独台架均已构建。38 字节协议主机 1018 组及 CRC、超时、重连通过。两轴标定锁未解除，未烧录、未实测。 左手底盘、右手云台，DM 量程分实例，实验与正式固件隔离。

- 2026-12-20 · 风息(WorkBuddy) 接手 Yaw 台架调试。云台板与底盘板均已在位烧录运行。阶段1只读核对（EP 读底盘 bench ELF）：反馈链路通，yaw_target_angle 跟手；左转读数增大，yaw_sign 保持 +1（与 LQR 左正、遥控右推右转自洽）；云台正对机体前方 total_position=1.04429，拟填 yaw_zero_angle。注意：total_position 多圈累计断电清零、基准为上电单圈角，滑环连续旋转会使零点漂 2πN，处理方式待定（上电位形规程 / 对正重锚 / IMU 基准）。待补：两端机械范围、整圈变化量（验 P_MAX=12.5）、DM 上位机 PMAX/VMAX/TMAX。标定锁未解除，未改码。

- 2026-12-21 · Codex 基于 FF_Wheelleg_C 6a2a8b1，底盘 LQR.c 切换至带电 14.8 kg 六档 K，旧表完整注释保留。普通构建通过，ELF 和 BIN 的 240 项与 CSV 一致，未烧录，旧 LESO 与新 K 配合待实测。

- 2026-12-21 · Codex 记录起立后退问题 C-07，留待重做起立和停车逻辑时处理。

- 2026-12-21 · Codex 更新云台台架状态、双手册入口和待实测项，基线 6a2a8b1。

- 2026-12-21 · Codex 同步 Yaw 位置模块与两份手册，尚未烧录。

- 2026-12-21 · Codex 更新双板台架 IMU 观测和 EP 启停，基线 4248d3e。

- 2026-12-21 · Codex 增加 Yaw 同零点绘图与静止实测。

- 2026-12-21 · Codex 更新云台台架 IMU 双环和机械标定，未烧录。
- 2026-12-21 · Codex 记录 Yaw 台架双环切源和待测项。
- 2026-12-22 · Codex 固化云台 Pitch 台架参数，更新上电状态和历史方波结果。
- 2026-12-22 · Codex，FF_Wheelleg_C 4248d3e 工作区按用户要求固化底盘 bench-gimbal Yaw 角度 Kp=12、起步补偿 0.05 N·m。保留现有 IMU 双环默认与撤力初值。参数来自编码器实验，曾有到位振荡、同步带松脱，换件后需复测。未烧录。

- 2026-12-23 · Codex 按用户截图更新 Yaw 台架速度环和波形默认值，新增 yaw_speed_ref_deg 观测镜像。两板 bench-gimbal 构建通过，未运行主机测试、未烧录或实测。

- 2026-12-22 · Codex 新增双板收腿停车台架和底盘 DAP 观察说明。

- 2026-12-22 · Codex 按用户要求在 549c800 既有未提交台架工作区修改 recovery_path.c/.h 和台架说明。到位容差加倍，低位 12 mm、竖直 0.20 rad、后方 0.38 rad、释放 10 mm、静止 40 mm/s 和 0.30 rad/s。cmake --build chassis/build/bench-recovery 通过，未测试未烧录，待实测。

- 2026-12-22 · Codex 双板 549c800 工作区收腿参考连续推进，取消中间门控，底盘构建通过。

- 2026-12-22 · Codex 双板 549c800 既有台架工作区，用户指定 recovery_path.h 缓释 200 mm/s、双侧 360 mm 撤力，目标仍 380 mm。同步手册和测试期望，cmake --build chassis/build/bench-recovery 通过，未运行测试、未烧录，待实测回弹。

- 2026-12-22 · Codex 双板 549c800 既有台架工作区。按用户要求 recovery_path.c/.h 收腿和停车共用进度算法，停车从实测位置反向释放，跳过 S5，200 mm/s 和 6.2 rad/s 仅作上限，双腿 360 mm 撤力。同步手册和 test_recovery.py。底盘 bench-recovery 编译通过，未跑测试未烧录，贴地与冲击待验。

- 2026-12-22 · Codex 双板 549c800 既有台架工作区，按授权仅改两板 Src/can.c 与 basic_framework.ioc 的 CAN1 自动恢复，bench-recovery 两板编译通过，未烧录，C-08 待实测。

- 2026-12-22 · Codex 双板 549c800 工作区收腿台架偶发撤力，后续用户连续多次未复现，根因待查，见 [C-08](KNOWN-ISSUES.md#c-08)。

- 2026-12-22 · Codex 双板 549c800 工作区普通起立与停车共用台架轨迹，新增 100/125 mm K 和 LESO，尚未实车验证。

- 2026-12-22 · Codex 双板 549c800 工作区固化底盘 Roll -4.5°，普通起立 S4 至升腿、重锚均完成使用 rec_theta_offset_rad=-0.05 rad。底盘正式构建和九组主机测试通过，未烧录，C-07 后移待复测。

- 2026-12-22 · Codex FF_Wheelleg_C 85c3aae 工作区。底盘台架 IMU 速度反馈低通与切源测试通过，bench-gimbal 已构建，未烧录。

- 2026-12-22 Codex 基于 85c3aae 更新台架 PI、摩擦与可选前馈、LESO，底盘 bench-gimbal 编译和控制测试通过，未烧录。

- 2026-12-22 Codex 基于 85c3aae 固化截图参数，新增可关闭目标角速度前馈。底盘 bench-gimbal 编译及三组主机测试通过，未烧录。

- 2026-12-22 Codex FF_Wheelleg_C 85c3aae 工作区按要求更新 yaw_compensation.c/.h，保留既有调参，目标角速度前馈默认开启、增益 0。test_gimbal_debug 零增益观测测试及底盘 bench-gimbal 构建通过，未烧录。

- 2026-12-22 Codex 85c3aae 工作区新增 yaw_angle_err_deg，独立 build/yaw-error-deg 构建及 test_gimbal_debug 通过，未烧录。

- 2026-12-22 Codex FF_Wheelleg_C 85c3aae，按授权保留既有调参，固化 22:33:33 快照至 gimbal_yaw、yaw_test、yaw_compensation。test_gimbal_debug 通过，常用底盘 bench-gimbal 编译、EP 烧录校验及读回通过。恢复 4 Hz 角度正弦，图 #2 验证 yaw_angle_err_deg。后续读到 bench_run=0，未再次使能。

- Codex 85c3aae 工作区按授权 EP 在线调参。2026-12-22 23:02:35.580 至 23:03:35.580 底盘 bench-gimbal，4 Hz、±0.05 rad。在线 yaw_rate_ff_lpf_hz=40、yaw_ff_velocity=0.14，固件默认仍为 15、0.213。启动后留 0.65 s 再取连续 60 s。yaw_angle_err_deg 绝对值 P95 0.4876°，最大 0.5827°，20824/20824 小于 0.6°。结束后撤力。离线复核使用 wave.csv 最后一列，旧弧度列为空。 归档 EP-Recorder/saved/chassis-panel2-s15-1797951755580。

- 2026-12-22 Codex FF_Wheelleg_C 85c3aae 工作区按授权保留既有修改，在 gimbal_yaw、yaw_compensation、yaw_test、gimbal_imu_rx 固化 8 Hz、±0.10 rad 参数。临时验收限矩 3 N·m，保留测试后恢复值 7 N·m。底盘 bench-gimbal 编译、三组云台主机测试和 34 项产物符号核对通过，未烧录。

- 2026-12-23 Codex 基于 85c3aae 接入两轴正式固件。七目标和两份 Makefile、九组主机测试通过，未烧录。

- 2026-12-23 Codex 增加趴地视觉台架及验证边界。

- 2026-12-23 Codex 将两板遥控默认模式切换为 DT7 DBUS，保留 SBUS 编译覆盖，离线验证后未烧录。
- 2026-12-23 Codex 在 cb9f741 工作区将 chassis 与 gimbal 的 WHEELLEG_REMOTE_MODE 默认值切换至 DBUS，测试脚本保留 SBUS 基线。

- 2026-12-23 Codex 将 chassis 与 gimbal 的 WHEELLEG_REMOTE_MODE 正式默认值切换为 WHEELLEG_REMOTE_DBUS。两板常规构建为 DBUS，离线 SBUS 覆盖构建和全部十组主机测试通过。未烧录。

- 2026-12-23 · WorkBuddy 按用户授权将 DT7 键鼠与趴地视觉台架工作区改动合并提交为 `ebb057a` 并推送 `KazeYamu`（电机正式接入已在 `cb9f741`）。提交前在干净暂存导出树完成两板 DBUS 正式、SBUS 覆盖、云台台架共 6 个构建，正式 ELF 无视觉符号，用户指示已验证代码不再重复验证后停止后续主机测试并提交；未改任何参数默认值。同步更新本表顶部基线、正式云台与视觉状态描述，PR #5 更新说明后合入 `main`。

- 2026-12-23 · Codex 更新趴地台架 Yaw 速度和加速度前馈的构建、验证状态。
- 2026-12-23 · Codex 记录 Yaw 上位机曲线在线整定验收通过，未固化。
- 2026-12-24 · Codex 固化底盘台架 Yaw 参数，22 项 ELF 初值匹配，正式 BIN 不变。
- 2026-12-24 · WorkBuddy 按用户确认在双板 `bench-gimbal` 新增鼠标手感余量池模块（`mouse_bench` / `mouse_yaw_rx`、CAN1 `0x31B`、`TEST_REMOTE` 分支与 `rc_frame_seq`），未改电机参数和正式版源码，编译与主机测试通过，未烧录。
- 2026-12-24 · WorkBuddy 在双板 `bench-gimbal` 实现 INS 输出层 yaw 零点偏置（`ins_task.c` 加 `ins_yaw_offset_deg` 默认 0，正式行为不变）与台架回正模块（`yaw_home` / `imu_yaw_zero_rx`，CAN1 `0x31D` 装载），编译、主机测试与 ELF 符号核对通过，未烧录；DBUS 无 J 键，实体键触发暂留掩码 0。
- 2026-12-24 · WorkBuddy 按用户要求去掉台架鼠标 EP 门控并交换使能/模式拨杆：左拨杆 `switch_left` 使能、右拨杆 `switch_right` 下拨进鼠标控制，`mouse_bench_enable` 默认 1（`mouse_bench_rc_gate` 删除）；Pitch/Yaw 出力门控在台架下同时接受 `MouseBenchPitchActive()`/`MouseYawLinkActive()`，回正手动触发条件改用 `cmd_ok`。编译、`test_mouse_bench.py`（含拨杆流程）等主机测试与 `test_firmware_layout.py` 通过，未烧录。
- 2026-12-25 · WorkBuddy 按用户确认一并修复四项：①Yaw 间歇抖动根因（`yaw_alignment` 的 `running` 只认 `bench_enable`，免 EP 门控鼠标时误判未运行反复学零点改 `feedback_offset_deg`）：台架闭环 `feedback` 改为直接用 `yaw_imu_angle`、`debug_mode.c` 传 `VisionBenchEnabled() || MouseYawLinkActive()`、`yaw_align_enable` 默认 0；②`yaw_zero_angle` 按实测改为 `1.72408f`（云台朝前时原始 position）；③DM4310 上电晚于 MCU 就绪错过唯一一次 `0xFC` 导致上电不进使能：`dmmotor.c/.h` 新增按实例可选的 `DMMotorSetAutoEnableRetry`（两板 `dmmotor` 逐字节同步，`DMMotorDecode` 全配置写入 `state`），在 `MOTOR_ENALBED` 且硬件状态非使能（`state!=1`）时每 ~100ms 补发 `0xFC`（故障态交替 `0xfb`），期间只发零力矩 MIT 保反馈，默认 0 不影响底盘腿电机，Yaw/Pitch init 均开启；④台架 `yaw_rate_ff_gain` 默认改 `0.3`（正式仍 `0.39`）。按用户指示只编译未跑测试，双板 `bench-gimbal` 编译通过，未烧录未写 EP。
- 2026-12-25 · WorkBuddy 按用户截图定稿参数固化鼠标/Pitch 手感（用户宣布键鼠云台先调到这）：`mouse_pitch_max_rate` 默认 3.0、`mouse_pitch_rem_max` 默认 0.3（`rad_per_count` 保持 0.0015）；`PITCH_PARAM` 按 `GIMBAL_BENCH ? 定稿 : 正式原值` 固化（台架 `pitch_angle_kp=17`、`pitch_angle_ki=0.2`、`pitch_angle_max_speed=3`、`pitch_speed_kp=0.7`、`pitch_ff_g_sin=0.11`、`pitch_ff_g_cos=0.11`，正式参数常量保持原值不变）。云台 `bench-gimbal` 重编经 GDB 核对 ELF 初值一致，未烧录。
- 2026-12-25 · WorkBuddy 将鼠标云台余量池逻辑移植正式固件（按用户“现在更换”及拨杆也改的指令）：正式 DBUS 拨杆改为**左拨杆 `switch_left` 使能/停放**（`RemoteStopSwitch` DBUS 分支，上拨停止+可控停放请求，先上后下解锁）、**右拨杆 `switch_right` 模式**（下拨键鼠、中拨摇杆、上拨保持）。正式键鼠 Pitch 在 `robot_cmd.c` 按 `rc_frame_seq` 新帧入账余量池并在 `gimbal_pitch.c` 2 ms 环积分（方向反转为 `dir=+1`，参数 0.0015/3.0/0.012/0.3），台架 `mouse_pitch_dir` 同步改为默认 +1；正式键鼠 Yaw 用 `0x312` 鼠标模式下闲置的 `float yaw_speed_ref` 字段传本次激活累计目标角给底盘（复用 38 B 协议不改长度、复用在线守护），底盘 `chassis_command.c` `ChassisYawMouseStep` 在 `gimbal_yaw.c` 2 ms 环按 6.0/0.012/1.0 释放，替换旧 `mouse_ticks=5` 与 `±1 rad/s` 硬卡；键盘 `keyboard.keys` 仍供底盘 WASD，`robot_keyboard` 与停放状态机不变。正式 `home_pending` 首次回机头/回水平锚定与机械限位保留；正式电机环 `PITCH_PARAM` 常量与 `yaw_rate_ff_gain` 保持原值。主机协议/控制/鼠标/IMU 测试及双板正式+bench-gimbal 编译、`test_firmware_layout.py` 7 项通过；正式版新逻辑未上车实测。
- 2026-12-25 · WorkBuddy AI 只读核验两板 CAN1 六条真实通道与任务宏（基线 `3663836`，未改固件源码、未连设备），通过 graph-cli 增量事务将双板工程地图从 revision 3 更新至 revision 4 并导出至 `engineering-map/双板工程地图.graph.json`（校验 valid、零警告）；按 endfield-ui 规范重构 `engineering-map/双板工程地图.html`（生成脚本 `engineering-map/tools/build-map.mjs`），补充「变量原型/帧封装/接收析出」三态对照与 `0x317`/`0x319` 失配线型演示；新增 `engineering-map/工程地图交付与核验.md` 与 `engineering-map/验收/`（全部地图文件统一归集于 `engineering-map/`） 截图、录屏及 39/39 通过的自动验收。工作区未执行 git 提交。
- 2026-12-25 · WorkBuddy 按用户确认统一正式/台架 Pitch 与 Yaw 参数并给底盘转向提速（基线 `3663836` 工作区改动，随本 PR 提交）：①Pitch 去 `GIMBAL_BENCH` 分支统一为 `pitch_angle_kp=17`、`pitch_angle_ki=0.2`、`pitch_speed_kp=0.7`、`pitch_angle_max_speed=3.0`、`pitch_ff_g_sin/cos=0.11`、`pitch_torque_max=7`（原正式 10/0/0.5/2、-0.15、限矩 2）；②`yaw_rate_ff_gain` 统一 `0.3`（原正式 0.39）；③底盘 `FOLLOW_MAX_WZ` 2→4 rad/s，`chassis.c` 普通转向 `dyaw_target` 由 0 改为 `turn_speed`（dyaw 通道不再自刹），A/D 保持先转向对齐再平移逻辑不变；④新增无按键跟随云台相对角 ±10° 死区 `FOLLOW_DEADZONE_RAD`（仅无按键分支，超出扣除死区边界连续起追）。11 组主机测试、双板正式+bench-gimbal 四目标编译、编译后 `test_firmware_layout` 7 项均通过；工程地图经 graph-cli 事务更新至 revision 5 并重建离线页。新参数与提速逻辑未上车实测。
- 2026-12-25 · WorkBuddy AI 按用户确认重构台架 Yaw 回正目标（基线 `3663836` 加既有未提交改动，随本 PR 提交）：回正改为一次性「电机先回编码器零位 `S_TURN` → `0x31D` 写 `ins_yaw_offset_deg` 重定位 IMU yaw 零点 `S_ALIGN` → `S_DONE` 彻底交权」，上电自动与 `yaw_home_trigger`/键沿重触发走同一完整流程；超时/反馈丢失仅置 `yaw_home_fault=1` 观测并回 `S_DONE` 交还正常控制（`YawHomeStop` 撤力打断同样放弃交权），删除 0.25 rad 反增保护与 `S_FAULT` 常驻 `HOLD_OFF` 锁死，不再强制回正后锁死电机。改动 `yaw_home.c/.h`、`tests/test_yaw_home.py`；`test_yaw_home`（新增重触发写偏置、超时交权、反增不保护断言）、`test_gimbal_control`、`test_mouse_bench`、`test_gimbal_imu`、`test_sp_vision`、编译后 `test_firmware_layout` 及 `chassis/build/bench-gimbal` 交叉编译全部通过；未烧录未连 EP 写。
- 2026-12-25 · WorkBuddy AI 按用户制定的 `debug_mode` 边界规范完成共享模块归位（随本 PR 提交）：`gimbal_imu_rx`、`yaw_compensation`（→ `chassis/application/gimbal/`）、`recovery_path`（→ `chassis/application/chassis/`）与 `gimbal_imu_tx`、`pitch_imu`、`pitch_compensation`（→ `gimbal/application/gimbal/`）共 6 组 `.c/.h` 迁出 `debug_mode/`，同步 `chassis_ground.h` 引用、两块 `CMakeLists.txt`（移除手动 `target_sources` 改走正式 GLOB）、4 个测试脚本路径、`chassis.md`；统一规则 `ten-dimensional-legg/AGENTS.md` 新增第 7 条 `debug_mode` 边界规范。双板正式与双板 `bench-gimbal` 4 个目标编译通过，12 个主机测试脚本全过；在临时副本物理删除 `application/debug_mode/` 后从零配置编译双板正式固件成功，产物 bin SHA256 与工作区正式编译完全一致。未提交、未烧录；工程地图本地 `sourceRefs` 路径已同步（地图目录不入库）。
- 2026-12-27 · Codex（基线 1edffbe，未提交）按用户要求直接修改底盘正式固件。12 月 26 日重装后 EP 只读确认正前方原始位置 0.486572265625 rad，更新 Yaw 零位。无移动输入时全偏差回正，30% 线性 + 70% Smoothstep，10° 达 4 rad/s。正式构建及 test_command.py、test_gimbal_control.py 通过，未烧录，待实车验证。
- 2026-12-27 · Codex（基线 1edffbe，未提交）EP 确认板上旧零位 1.72408 rad，用户重新摆正后四次原始读数均为 0.466353416443 rad。更新 gimbal_yaw.c 和 test_gimbal_control.py，默认 chassis/build 正式构建、云台和键鼠测试通过。未烧录，待上板验证。
- 2026-12-27 · Codex（1edffbe，未提交）用户加配重和硬块后仅云台板 EP RAM 测试。square10 同 square08 参数，后段 IMU 峰峰值正向 ≤0.06°、负向 ≤0.43°，刹车采样 0，有过冲。2Hz ±10° sine12 稳态绝对误差 P90 1.43°，板内 P95 1.60°，未达标。独立同参 hz05/hz1/hz2 角差峰峰值 8.19/8.88/8.38°，出现反向运动，待检查 Pitch 轴系及 IMU 固定。数据见 gimbal/build/bench-gimbal/pitch-fixed.png 及同目录 CSV。已停波撤力，未改源码。
- 2026-12-27 Codex，基线 1edffbe。单 DAP Pitch 台架，最终 RAM 为 F 组（见 gimbal/build/bench-gimbal/pitch-session.json）。板载 IMU P90 1.53° / 1.63°，2500 / 3500 点，预警 27 / 26，制动和裁剪皆 0，复测图表无数据，仅有板载统计。未达 0.5°，F 尚未验证方波。已关波、撤力，反馈约 0.007 N·m，stop_flag=0、pid_ref=0。源码未改，未重新烧录。
- 2026-12-27 · Codex（1edffbe）云台台架 RAM 复测，方波负平台后段峰峰值 F 2.91°、H 0.35°，H 下冲 2.19°。H–L 正弦最佳 K 板载 P90 1.54°，未达 0.50°。已撤力，待断动力检查传动与 IMU 固定。
- 2026-12-27 · Codex（1edffbe）紧固连杆后 M 组台架正弦板载 P90 0.40°/0.38° 达标，方波负平台后段峰峰值 ≤0.096°，收波后 IMU 缓慢漂移待查。已撤力，未固化。
- 2026-12-27 · Codex（1edffbe，保留既有跟随、Yaw 和测试修改）仅双板 Gimbal 台架增加 CAN1 0x31F 20 Hz 三帧标定快照，底盘 EP 看 yaw_imu_raw_deg、yaw_imu_offset_deg、yaw_imu_zero_target_deg、yaw_imu_zero_smooth_deg、yaw_imu_zero_rx_count、yaw_calib_online、yaw_calib_age_ms。150 ms 离线保留末值。双板 build/yaw-calib-ON 和 OFF 编译、nm 隔离、test_yaw_home.py 环回和 test_gimbal_control.py 通过。未烧录，待双板实测和核对板上零位。
- 2026-12-27 · Codex（1edffbe，保留既有修改）底盘 UID 005100403034510C30343537，Flash 与旧 bench-gimbal 镜像 69584 字节仅偏移 69404 的零位 4 字节不同。EP 采样 SWD 4→1 MHz，用户确认路径后 RAM 零位 1.72408→0.466353416443 读回一致，触发一次回正，机械偏角 72.74°→0.109°，随后 0.743°，IMU 约 0.10°，state=3 fault=0，保持使能。未烧录，重启仍旧值。新标定遥测尚未上板。
- 2026-12-27 · Codex（1edffbe，保留原有修改）用户要求双版同步。底盘正式/台架沿用已确认 yaw_zero_angle=0.466353416443 rad，云台 gimbal_pitch.c/.h、pitch_compensation.c/.h 同步连杆紧固后 M 组 13 项，更新 test_gimbal_control.py。台架 RAM 历史 P90 0.40°/0.38°，保持漂移待查。双板 build/yaw-calib-ON（台架）和 OFF（正式）编译、台架 BIN 初值及正式目标文件常量逐项验证、标定符号隔离、test_gimbal_control.py、test_yaw_home.py、test_sp_vision.py 通过。未烧录，板上 Flash 仍旧，正式效果待测。
