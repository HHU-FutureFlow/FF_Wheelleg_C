# FF_Wheelleg_C · RoboMaster 轮腿机器人双板固件

HHU FutureFlow 战队基于两块 RoboMaster C 板（STM32F407）开发的串联轮腿机器人固件。云台板解析遥控输入，底盘板用本地 IMU 和电机反馈完成十维平衡控制。当前版本集中在底盘控制与板间通信，云台电机控制尚未启用。

[快速构建](#快速构建) · [底盘控制](#底盘控制) · [工程状态](.Doc/STATUS.md) · [已知问题](.Doc/KNOWN-ISSUES.md)

## 接线与任务分工

**SBUS 接收机接云台板 USART3。** 两块板通过 CAN1 连接。底盘板保留原有电机接线，使用自身的 BMI088 采集姿态数据。

```text
遥控器 → SBUS 接收机 → 云台板 USART3
                         │
                    RobotCMDTask 约 200 Hz
                         │ CAN1 · ID 0x312
                         ▼
电机反馈、IMU ────────→ 底盘板 ChassisTask 目标 1 kHz
                         │
                         ▼
                   四个关节电机、两个轮电机
```

| 固件目录 | 编译角色 | 主要入口 |
| --- | --- | --- |
| [gimbal/](gimbal/) | `GIMBAL_BOARD` | [解析 SBUS](gimbal/modules/remote/remote_control.c)、[生成并发送指令](gimbal/application/cmd/robot_cmd.c) |
| [chassis/](chassis/) | `CHASSIS_BOARD` | [接收板间指令](chassis/application/chassis/chassis_command.c)、[执行平衡控制](chassis/application/chassis/chassis.c) |

两块板各自调度。遥控杆静止时，云台板仍周期发送指令。两次指令之间，底盘板沿用最近的有效目标，每拍用最新反馈计算输出。图中频率为设计值，实际周期待测。

## 快速构建

在 Windows 上安装 Git、CMake 3.16 或更高版本、Ninja 和 Arm GNU Toolchain（`arm-none-eabi-gcc`）。在 PowerShell 中执行以下命令。

```powershell
git clone https://github.com/HHU-FutureFlow/FF_Wheelleg_C.git
Set-Location FF_Wheelleg_C
.\chassis\scripts\project.ps1 -Action build
.\gimbal\scripts\project.ps1 -Action build
```

普通构建默认使用 `Debug` 配置，台架调试模式关闭。上述命令只编译，不烧录。工具路径配置见[构建指南](chassis/PORTABLE_BUILD.md)。

| 目标板 | 输出目录 | 产物 |
| --- | --- | --- |
| 底盘板 | `chassis/build/` | `basic_framework.hex`、`.bin`、`.elf` |
| 云台板 | `gimbal/build/` | `basic_framework.hex`、`.bin`、`.elf` |

**两板产物同名，请按目录区分。** 调试时使用与目标板固件对应的 ELF。

## 底盘控制

- [状态观测](chassis/application/chassis/balance.c) 根据关节反馈和机体姿态解算腿长、腿角等状态。[十维 LQR](chassis/application/chassis/LQR.c) 使用六档腿长增益，配套 [LESO 参数表](chassis/application/chassis/leso_tables.c)。
- [气弹簧模型](chassis/application/chassis/chassis_gas_spring.c) 默认开启静力与滞回补偿。在 [VMC](chassis/application/chassis/VMC.c) 映射前扣除弹簧提供的轴向力，[地面反力观测器](chassis/application/chassis/grf_observer.c) 在反算支撑力时加回弹簧贡献。
- [起立与自救](chassis/application/chassis/chassis_recovery.c)、[停车](chassis/application/chassis/chassis_park.c) 分别由独立状态机处理。参数与调用顺序见[底盘模块说明](chassis/application/chassis/chassis.md)。

## 上电与通信保护

| 条件 | 当前固件行为 |
| --- | --- |
| 遥控在线，SWA 保持上挡上电 | 零力等待。先识别到上挡，再拨到下挡才允许使能 |
| 底盘尚未收到首个有效指令包，或约 100 ms 未收到完整且 CRC 正确的包 | 板间保护触发，六个电机直接零力，跳过收腿 |
| 已使能，SBUS 离线但 CAN1 仍正常 | 行驶输入失效，机体可能继续平衡。关闭遥控器不能保证撤力 |

> **实车验证边界**
> 当前参数对应 V15 无云台配置。上电前请阅读 [C-04 电机线程数组越界风险](.Doc/KNOWN-ISSUES.md#c-04) 和 [C-05 关节标定](.Doc/KNOWN-ISSUES.md#c-05)。在零力状态核对左右腿解算与实际姿态。现有停车流程撤力时可能出现气弹簧回弹。

## 验证与开发资料

两板普通构建已通过。已在实板上验证云台板接收 SBUS 和 CAN1 单向通信。当前版本的双板整车闭环、断联恢复和气弹簧补偿效果仍待实车验证。

[主机回归脚本](tests/test_command.py) 覆盖 1013 组指令比对，以及 CRC、超时与重连。运行 `python tests/test_command.py` 需要 Python 3、主机 GCC 和同级目录 `../ten-dimensional-legg/` 中匹配的单板源码。仅克隆本仓库可以构建两板固件，无法独立运行这项比对。

双板进度以根目录的[状态记录](.Doc/STATUS.md)、[迁移清单](双板迁移待办.md)和[改动记录](.Doc/CHANGELOG.md)为准。两板子目录中的历史交接文档保留了单板开发背景。

## 许可与致谢

两份工程保留了 NeoZng 的 MIT 许可声明，见 [chassis/LICENSE](chassis/LICENSE) 和 [gimbal/LICENSE](gimbal/LICENSE)。第三方驱动和中间件的许可见各组件目录。
