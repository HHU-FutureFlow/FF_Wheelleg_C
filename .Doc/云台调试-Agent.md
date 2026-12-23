# Agent 云台台架操作手册

适用于 FF_Wheelleg_C，2026-12-21。先读工作区 [统一规则](../../ten-dimensional-legg/AGENTS.md) 和[人工调参手册](云台调试手册.md)。人工版是参数字典，本文规定如何绑定、采集、评估和交接。当前交付包括板内实验和可写参数，未部署自主寻优服务。硬件操作以当次任务授权为准。

## 开始前核对

1. 在 FF_Wheelleg_C 查 git status、分支、目标文件差异。核实是双 C 板。勿套用单板、MC02 或 12 月 20 日交接中的许可位。当前台架使用各板独立 bench_run 许可，不写遥控状态、不强制在线、不改标定锁。
2. 本次用相同构建版本的两份 bench-gimbal。云台板绑定 Pitch，底盘板绑定 Yaw。探针按当次枚举、芯片和 ELF 验证，历史序列号只作线索。在对应 EP 工作区核对连接、目标、符号和固件匹配，板端变量必须持续刷新。确认两轴 bench_run=0，右杆归中，轮腿物理断电。若 EP 桥不可用或镜像不匹配，报告具体限制。不要把编译成功解释成板已更新。
3. 构建和自检命令在双板根目录执行。最后一个检查需要五份 ELF，独立底盘实验构建仅供隔离检查。

```powershell
./gimbal/scripts/project.ps1 -Action build
./chassis/scripts/project.ps1 -Action build
./gimbal/scripts/project.ps1 -Action build -BenchDebug -BenchTarget Gimbal
./chassis/scripts/project.ps1 -Action build -BenchDebug -BenchTarget Gimbal
./chassis/scripts/project.ps1 -Action build -BenchDebug -BenchTarget Chassis
python -B tests/test_command.py
python -B tests/test_dm_motor.py
python -B tests/test_gimbal_control.py
python -B tests/test_gimbal_debug.py
python -B tests/test_gimbal_imu.py
python -B tests/test_firmware_layout.py
```

| 目标 | ELF 相对路径 | 最小符号核对 |
|---|---|---|
| 云台板 | gimbal/build/bench-gimbal/basic_framework.elf | PitchTestUpdate、pitch_wave_enable、pitch_debug_speed_ref |
| 底盘板 | chassis/build/bench-gimbal/basic_framework.elf | YawTestUpdate、yaw_wave_enable、yaw_speed_ref。无 ChassisInit、ChassisActuatorsInit |

未在本次任务中烧录。实际烧录必须以当轮用户授权为准，按 EP 一次性计划流程执行并校验读回。主机控制桩用 P 运算、虚拟时间和电机反馈，不能证明真实 PID 时序、机械制动距离、方向、最大可达速度及采样带宽。

## EP 读写约定

- 枚举及开关为 uint8_t，sign 为 int8_t，连续参数为 float。前缀为 pitch_ 或 yaw_。参考人工版字典。先读取两轴完整配置快照，保存板号、ELF 哈希和时间。不要写入观测变量或 PID 内部缓存。
- 先确认谁在写哪个参数，避免与用户并发覆盖。参数逐个读回验证，浮点数按单精度容差比较。多变量写入不具原子性，切模式在本轴 bench_run=0 时做。只在用户授权的台架范围内进行在线调参。
- 台架独立使用 yaw_bench_run / pitch_bench_run。SW0、遥控掉线、IMU 超时和 EP 断开都不会代替撤力。关闭波形后 Yaw 可能位置保持，Pitch 可能跟随摇杆。确认急停断电手段。正式版 SW0 使能时回正，SW3 控制右杆输入，不含台架启停变量。
- 先确认两轴 ramp_test、inertia_test、wave_enable 均为 0，test_conflict 为 0。辨识是直接力矩模式，常规自动调参不调用。旧 pid_enable、speed_test、step_test、sine_test 不存在。先写目标环、类型、幅值、周期、相位、偏置和占空比，最后写 wave_enable=1。经授权写本轴 bench_run=1 并读回后观察 wave_running 和反馈。若位置不符、失联、出现自激、长期饱和或制动，立即撤力并通知操作者，写入不可用时物理断电，确认撤力后再排查。
- 速度环 wave_loop=0，角度环为 1。wave_type 依次为 0 正弦、1 方波、2 往复斜坡。仅修改周期会保留相位。切换环路或波形类型会重启和重新取中心。切环必须重新核对 offset 的单位。Pitch 从水平初试速度可选 ±0.2 rad/s、周期 2 s、占空比 0.5、相位和偏置 0。先根据当前角度、行程和制动距离核算位移。Pitch 上电撤力且波形关闭，预设 1 s 角度正弦、振幅 0.15 rad，速度模式振幅 0.3 rad/s。
- 前馈总开关及加速度开关初始均 1，Yaw 摩擦和起步为 0.33、0.05 N·m，外环 Kp=12 来自编码器测试。曾有同步带松脱及到位振荡，换件和切换 IMU 后需复测，Pitch 摩擦 0.255 N·m，重力两项均为 −0.15 N·m。先核对实际参数。Pitch 制动模型用 brake_inertia 和 brake_load，勿当成前馈项清零。Yaw 正式与台架均使用连续多圈角。标准 DM4310 的 MIT 标尺预设 12.5 / 30 / 10，双轴电机内部寄存器仍待实读。峰值上限不能用作持续激励目标。

## 采样与迭代

第一组优先采集下列变量，保留真实时间戳、单位、采样率和丢点。EP 带宽不足时分组复测。两板时钟没有同步保证。

```text
pitch_wave_running pitch_wave_value pitch_target_angle pitch_actual_angle
pitch_debug_speed_ref pitch_actual_speed pitch_debug_velocity_pid
pitch_pid_torque pitch_debug_ff pitch_debug_torque pitch_actual_torque pitch_limit_brake

yaw_wave_running yaw_wave_value yaw_target_angle yaw_actual_angle
yaw_speed_ref yaw_actual_speed yaw_pid_torque yaw_debug_ff yaw_torque yaw_actual_torque
```

1. 选一轴一环，固定波形和负载。先记录基线，分出正负半周期。切换后排除复位过渡。剔除反馈超时、制动、丢点或目标裁剪片段，单独报告失效原因。速度环只分析速度目标和实际速度，角度目标是反馈占位。角度环用限幅后目标，同时检查 wave_value 是否已被裁剪。
2. 速度方波先检查指令方向、速度跟随和力矩饱和，再调整 speed_kp。仅有可重复静差再评估 speed_ki，检查积分限幅。speed_kd 对测量微分，先看噪声。固定内环后用角度方波调 angle_kp、ki、kd。Pitch 同时比较原始速度与实际送入 PID 的滤波速度。Ki 改为零不保证旧积分立即消失，需要重新复位作对照。
3. 对每次阶跃用真实阶跃高度计算 10% 至 90% 上升时间、方向归一化超调、进入并保持在规定误差带内的稳定时间和平台末段均差。记录误差带和噪声底，半周期内未稳定就标未稳定。正弦取完整周期，计算 RMS 误差、基频幅值比和相位滞后。斜坡分别比较匀速段与换向峰值。按时间统计指令达到实际限幅的占比，识别限幅主导的慢响应。
4. 同一轮只改一个量，保留修改前后的完整周期。依据用户优先指标比较响应、稳定性和峰值，出现退化时在获准范围内恢复上一组且读回。不可跨轴照搬增益。一次只引入一种补偿，先核对力矩方向和量纲。反向、起步和刹车可叠加，要一起看最终限幅。
5. 结束先写本轴 bench_run=0 并读回，确认最终力矩指令归零、波形停止和反馈稳定，清除本轮实验开关。保存候选参数和基线差异。未获固化授权不改正式参数、不提交。

## 交接模板

```text
日期、操作者、授权范围、板卡、探针、ELF 路径和哈希
轴、环、负载、起始角、波形、幅值、周期、偏置、相位、占空比
参数原值 → 新值 → 读回，生效时间，原始数据路径
实际采样间隔、有效周期数、剔除区间及原因
上升时间、超调、稳定时间、静差、RMS、幅值比、相位、饱和占比
异常、恢复值、最终 bench_run 与实验状态、是否固化、待办
```

## Yaw 定位验收

底盘板正式版和 bench-gimbal 均用 `application/gimbal/yaw_position.c` 的 YawPositionUpdate。在本轴 bench_run=0 时采集 yaw_motor_feedback.position、yaw_motor_feedback.total_position、yaw_position_valid、yaw_history_valid、yaw_actual_angle、yaw_relative_angle、yaw_net_angle、yaw_net_turns。核对[人工版验收步骤](云台调试手册.md)。不要向电机发写零命令。

- 连续控制用 yaw_actual_angle，车头偏角用 yaw_relative_angle，净转动用 yaw_net_angle。偏角差需 WrapPi，勿将跨 ±π 视为突跳。主动归中、整车跟随、惯性航向未接入。
- 上电首帧由原始反馈和车头标定确定方向，随后使用驱动展开量的差值。连续两拍位置差超过 0.5 rad 或改变零点、方向会撤力并重新同步。yaw_history_valid=0 时不能声称持有上电以来的完整圈数。
- 记录电机和主控是否同时掉电。若只有主控重启或总线重连且电机仍保留此前 25 rad 的回绕，绝对方向可能存在每次回绕约 0.133 rad 的偏差。先核对已知车头方向，不自动改零点。电机和主控共同冷启动的首帧一致性仍待实机验证。

## 云台 IMU 对照采集

按[手动版第 0 节](云台调试手册.md)在 chassis 工作区读数。云台板 bench-gimbal 独立低优先级 INS 任务目标 1 kHz，初始化沿用 BMI088 静态校准，成功后目标每 2 ms 发最新数据。CAN1 标准帧 0x315，8 字节小端，依次为 int16 Yaw ×100（°）、int16 Gyro Z ×1000（rad/s）、int16 校正后物理 Pitch ×100（°）、uint16 序号。0x316 仅为 BSP 反向占位。原 0x312 不变。

先用 gimbal_imu_online、gimbal_imu_rx_count、gimbal_imu_lost_count、gimbal_imu_seq、gimbal_imu_age_ms 判定连续区间。20 ms 无新帧则离线。离线后重建角度，禁止跨段积分。序号按发送尝试递增，不代表每次 INS 都准时。age 是接收年龄，不能直接当端到端延迟。云台板 gimbal_imu_tx_drops 统计非法值及邮箱失败，只有连接该板才能直接读取。

先保持两轴撤力。底盘固定，Pitch 水平。检查 yaw_actual_angle_deg、yaw_imu_angle_deg 去起点后的方向及比例，再比较 yaw_actual_speed_deg、yaw_imu_speed_deg 和 pitch_imu_angle_deg。Z 轴未做安装旋转或欧拉角速度换算。不得把 IMU 相对启动航向当车头绝对角。Yaw 台架的 yaw_angle_source、yaw_speed_source 默认均为 1，分别选择连续航向和机体 Z 轴角速度。写 0 选电机。yaw_feedback_angle_deg、yaw_feedback_speed_deg 显示实际闭环输入。切源立即生效，建议在 yaw_bench_run=0 时切换。未对齐时使用原始连续角。IMU 超时不撤力，反馈保持末值，重连重新展开可能跳角。

## Yaw 对齐观测

角度实验前保持 yaw_bench_run=0，等 yaw_align_enable=1、yaw_align_valid=1、yaw_align_reset=0。静止时采集 150 个不同序号，运行中锁定，掉线后须撤力重新对齐。画 yaw_plot_target_deg、yaw_plot_encoder_deg、yaw_plot_imu_deg。仅取波形运行、角度模式、定位和 IMU 均有效且已对齐的片段。分别统计 yaw_plot_encoder_err_deg、yaw_plot_imu_err_deg 绝对值不超过 0.5° 的时间比例。yaw_plot_sensor_err_deg 为两反馈对齐后之差。静止自动更新会消除慢变化，观测原始零漂仍用 yaw_imu_diff_deg。

## 本机 Pitch 台架标定

本机云台板相对底盘绕 Z 旋转 90°。物理上仰时 INS.Roll、INS.Gyro[1] 和电机原始角均减小。勿套用步兵 INS.Pitch / Gyro[0]。云台板 0x315 的第三项与本地标定同源。保持 pitch_bench_run=0，先按[手动版第 3 节](云台调试手册.md)核对 pitch_encoder_raw_rad、pitch_imu_raw_deg、pitch_imu_raw_speed 和两路在线位。台架初值为机械水平 −2.682 rad、上下限 +0.62520 / −0.56119 rad，IMU 零点暂定 0°，两个方向均 −1。仅适用于当前装配。正式版同步该标定和双环参数，限矩 2 N·m。2026-12-22 台架角度 PID 为 10/0/0，限速 2 rad/s，速度 PID 为 0.5/0.021/0.0021，积分限幅 2 N·m，微分低通 1 ms。

pitch_angle_source 和 pitch_speed_source 默认 1，0 选择编码器。失效或运行中改源时检查 pitch_bench_run 是否清零，勿自动恢复。以 pitch_target_angle_deg、pitch_feedback_angle_deg 和 pitch_angle_err_deg 验收，内环画 pitch_speed_ref_deg、pitch_feedback_speed_deg。另存电机机械角、制动状态、原始传感器信号、PID 及最终力矩。pitch_debug_torque 是电机方向，pitch_actual_torque 是上仰为正的轴方向。注意符号再比较。速度直通不具备角度保持，辨识给直接力矩。校准后先验证出力方向，再评价动态稳定性。

- 2026-12-23 Codex 区分正式双板和台架操作入口。
