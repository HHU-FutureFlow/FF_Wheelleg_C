# DT7 键鼠控制框架

2026-12-23 · FF_Wheelleg_C，基线 cb9f741。Codex 当时仅做离线构建和主机测试、未烧录。**两板默认改选 DBUS。** 同日用户实车反馈键鼠基本逻辑通过、整车可正常接收响应控制；灵敏度、平滑度与运动参数尚未整定，正式电机环参数仍为 `const`（不可 EP 在线写）。

## 板间分工

- 云台板 [RemoteChassisSet](../gimbal/application/cmd/robot_cmd.c#L296) 识别在线、拨杆和输入来源。键鼠态转发原始键位和已解包的鼠标 X，鼠标 Y 在 [GimbalMousePitch](../gimbal/application/cmd/gimbal_mouse.c#L6) 转成本板 Pitch 的输入。无 WASD 解算、速度档、腿长档或 R 状态。摇杆态转发左杆原始通道，右杆给两轴角速度意图。
- 底盘板 [ChassisCommandReceive](../chassis/application/chassis/chassis_command.c#L41) 处理鼠标 X。命令原帧单独缓存，[ChassisTask](../chassis/application/chassis/chassis.c#L953) 每拍复制后交给 [RobotKeyboardUpdate](../chassis/application/chassis/robot_keyboard.c#L24)，不反写 CAN 快照。由底盘按键位生成纵向速度、转向、档位和旋转请求。
- [ChassisFollowStep](../chassis/application/chassis/chassis_follow.c#L7) 以本板 Yaw 编码器相对车头角为依据，左正、单位 rad。误差为云台相对角加目标机头偏角后回绕。转向时扣除 LQR 已积累的目标领先角，再限制航向目标变化速度。保留原位置锚定、起立、停车、悬空处理和 LQR。
- CAN1 0x312 仍为 38 字节。只在 DT7 对应模式下复用 chassis_speed_buff 四字节：CHASSIS_FOLLOW_GIMBAL_YAW 为 uint16 键位和 int16 鼠标 X，CHASSIS_DT7_STICK 为两个 int16 左杆通道。REC1 和 SBUS 保留原布局。两板必须选择同一输入配置。

## 操作约定（DBUS 分支）

| 输入 | 行为 |
|---|---|
| 右拨杆 | 先见上挡，中、下使能，上拨受控停车。沿用既有云台复位和底盘停车 |
| 左拨杆 | 上挡站立保持，中挡摇杆，下挡键鼠 |
| W / S | 枪口方向前进 / 反向倒车 |
| A / D | 向枪口左 / 右 90° 平移，通过机身转向和纵向驱动实现 |
| W+A / W+D | 机头相对枪口 +45° / −45°，前进 |
| S+A / S+D | 机头相对枪口 −45° / +45°，倒车 |
| 松开方向键 | 同拍撤销平移并给出回正目标，实际转回仍受转速限制 |
| R | 单击切换固定正方向小陀螺，复用 spin_wz，旋转期间平移为零。退出后恢复跟随 |
| C / Shift | 0.5、1、1.5 m/s，中档起步；按住 Shift 乘 1.5，最高 2.25 m/s 为意图值 |
| Z | 0.15、0.25、0.35 m 循环，中档起步，沿用原腿长斜坡 |

对向键抵消，斜向速度归一化。到位直接反向时保留机头方向；未到位时按新方向重新转向。按键切入时仅同步已有键位，点按功能从新的上升沿开始。退出键鼠清旋转和换向历史，重连首包恢复中档。鼠标每份位移只消费一次，底盘 X 最长作用 5 个 1 ms 周期。现有 VT02 后备路径仍独立。

## 离线验证与待定项

两板 robot_def.h 的 WHEELLEG_REMOTE_MODE 默认 WHEELLEG_REMOTE_DBUS。SBUS 对照构建可向两板分别传 -DWHEELLEG_REMOTE_MODE=WHEELLEG_REMOTE_SBUS。python tests/test_command.py 复用实际 DBUS 解包和 CAN 分帧校验，覆盖模拟拨杆、键位、换向、跟随、档位及停车。

[跟随初值](../chassis/application/chassis/chassis_follow.h) 为 10° 移动窗口、2° 到位；2026-12-25 起航向目标角速度上限 `FOLLOW_MAX_WZ` 由 2 提至 **4 rad/s**，2026-12-26 取消无移动输入时的 ±10° 死区，按完整相对角回正。令 x = min(|偏角| / 10°, 1)，转速上限为 4 × [0.3x + 0.7x²(3 − 2x)] rad/s，仍扣除已下发的航向增量。WASD 有移动输入时沿用原对齐逻辑，且普通转向 `dyaw_target` 同步给 `turn_speed`（原置 0，避免 LQR dyaw 通道自刹，`chassis.c`）。窗口内采用半余弦，5° 时为一半，10° 边界为零，实际输出还受原有 0.02 m/s 死区影响。[底盘键鼠初值](../chassis/application/chassis/robot_keyboard.h) 和鼠标灵敏度均待实测。未验证真实 DT7 键位、方向和传输节拍。暂不实现空格跳跃、上台阶键、朝向锁定、非跟随模式及发射控制。

- 2026-12-23 Codex 将两板默认输入切换为 DBUS。

- 2026-12-23 Codex 经用户要求将两板正式构建默认协议切换为 DBUS。

- 2026-12-23 WorkBuddy 核对正式电机环接入并随本次提交合并 DT7 键鼠与趴地视觉台架工作区改动；按用户反馈更新 DT7 基本逻辑实车状态，未改任何参数默认值，未烧录。
