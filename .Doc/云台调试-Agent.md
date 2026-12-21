# Agent 云台台架操作手册

适用于 FF_Wheelleg_C，2026-12-21。先读工作区 [统一规则](../../ten-dimensional-legg/AGENTS.md) 和[人工调参手册](云台调试手册.md)。人工版是参数字典，本文规定如何绑定、采集、评估和交接。当前交付包括板内实验和可写参数，未部署自主寻优服务。硬件操作以当次任务授权为准。

## 开始前核对

1. 在 FF_Wheelleg_C 查 git status、分支、目标文件差异。核实是双 C 板。勿套用单板、MC02 或 12 月 20 日交接中的许可位。当前 SW0 是两轴共用的人工运动许可，不写遥控状态、不强制在线、不改标定锁。
2. 本次用相同构建版本的两份 bench-gimbal。云台板绑定 Pitch，底盘板绑定 Yaw。探针按当次枚举、芯片和 ELF 验证，历史序列号只作线索。在对应 EP 工作区核对连接、目标、符号和固件匹配，板端变量必须持续刷新。确认 SW0 上拨，右杆归中，轮腿物理断电。若 EP 桥不可用或镜像不匹配，报告具体限制。不要把编译成功解释成板已更新。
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
python -B tests/test_firmware_layout.py
```

| 目标 | ELF 相对路径 | 最小符号核对 |
|---|---|---|
| 云台板 | gimbal/build/bench-gimbal/basic_framework.elf | PitchTestUpdate、pitch_wave_enable、pitch_debug_speed_ref |
| 底盘板 | chassis/build/bench-gimbal/basic_framework.elf | YawTestUpdate、yaw_wave_enable、yaw_speed_ref。无 ChassisInit、ChassisActuatorsInit |

未在本次任务中烧录。实际烧录必须以当轮用户授权为准，按 EP 一次性计划流程执行并校验读回。主机控制桩用 P 运算、虚拟时间和电机反馈，不能证明真实 PID 时序、机械制动距离、方向、最大可达速度及采样带宽。

## EP 读写约定

- 枚举及开关为 uint8_t，sign 为 int8_t，连续参数为 float。前缀为 pitch_ 或 yaw_。参考人工版字典。先读取两轴完整配置快照，保存板号、ELF 哈希和时间。不要写入观测变量或 PID 内部缓存。
- 先确认谁在写哪个参数，避免与用户并发覆盖。参数逐个读回验证，浮点数按单精度容差比较。多变量写入不具原子性，切模式在 SW0 上拨时做。只在用户授权的台架范围内进行在线调参。
- SW0 上拨撤力。EP 断开不撤力。波形关闭后无其他实验即回到摇杆，另一轴也受 SW0 控制。失联撤力但不清波形配置，重连可能重新受控。不要通过制造实验冲突、填 NaN 或设非法周期充当停机开关。
- 先确认两轴 ramp_test、inertia_test、wave_enable 均为 0，test_conflict 为 0。辨识是直接力矩模式，常规自动调参不调用。旧 pid_enable、speed_test、step_test、sine_test 不存在。先写目标环、类型、幅值、周期、相位、偏置和占空比，最后写 wave_enable=1。人下拨 SW0 后观察 wave_running 和反馈。若位置不符、失联、出现自激、长期饱和或制动，立即通知操作者上拨，确认撤力后再排查。
- 速度环 wave_loop=0，角度环为 1。wave_type 依次为 0 正弦、1 方波、2 往复斜坡。仅修改周期会保留相位。切换环路或波形类型会重启和重新取中心。切环必须重新核对 offset 的单位。Pitch 从水平初试速度可选 ±0.2 rad/s、周期 2 s、占空比 0.5、相位和偏置 0。先根据当前角度、行程和制动距离核算位移。默认 0.8 rad/s、3 s 仅是存储初值。
- 前馈总开关及加速度开关初始均 1，系数初始为 0。首轮核实 debug_ff 为 0。Pitch 制动模型用 brake_inertia 和 brake_load，勿当成前馈项清零。Yaw 正式与台架均使用连续多圈角。标准 DM4310 的 MIT 标尺预设 12.5 / 30 / 10，双轴电机内部寄存器仍待实读。峰值上限不能用作持续激励目标。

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
5. 结束由人上拨 SW0，确认最终力矩指令归零、波形停止和反馈稳定，清除本轮实验开关。保存候选参数和基线差异。未获固化授权不改正式参数、不提交。

## 交接模板

```text
日期、操作者、授权范围、板卡、探针、ELF 路径和哈希
轴、环、负载、起始角、波形、幅值、周期、偏置、相位、占空比
参数原值 → 新值 → 读回，生效时间，原始数据路径
实际采样间隔、有效周期数、剔除区间及原因
上升时间、超调、稳定时间、静差、RMS、幅值比、相位、饱和占比
异常、恢复值、最终 SW0 与实验状态、是否固化、待办
```

## Yaw 定位验收

底盘板正式版和 bench-gimbal 均用 `application/gimbal/yaw_position.c` 的 YawPositionUpdate。在 SW0 上拨时采集 yaw_motor_feedback.position、yaw_motor_feedback.total_position、yaw_position_valid、yaw_history_valid、yaw_actual_angle、yaw_relative_angle、yaw_net_angle、yaw_net_turns。核对[人工版验收步骤](云台调试手册.md)。不要向电机发写零命令。

- 连续控制用 yaw_actual_angle，车头偏角用 yaw_relative_angle，净转动用 yaw_net_angle。偏角差需 WrapPi，勿将跨 ±π 视为突跳。主动归中、整车跟随、惯性航向未接入。
- 上电首帧由原始反馈和车头标定确定方向，随后使用驱动展开量的差值。连续两拍位置差超过 0.5 rad 或改变零点、方向会撤力并重新同步。yaw_history_valid=0 时不能声称持有上电以来的完整圈数。
- 记录电机和主控是否同时掉电。若只有主控重启或总线重连且电机仍保留此前 25 rad 的回绕，绝对方向可能存在每次回绕约 0.133 rad 的偏差。先核对已知车头方向，不自动改零点。电机和主控共同冷启动的首帧一致性仍待实机验证。
