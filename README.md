# FF_Wheelleg_C · C 板双板开发目录

截至 2026-12-17，底盘使用 `CHASSIS_BOARD`，云台使用 `GIMBAL_BOARD`。此前已实测云台接收 SBUS 和 CAN1 单向通信。两板普通构建通过，主机 1013 组指令比对及 CRC、超时、重连测试通过。未烧录，双板实车效果待验证。

双板导入提交为 `c189ea5`（`KazeYamu` 分支）。本次同步 V15 无云台过渡参数。上板前核对[已知问题](.Doc/KNOWN-ISSUES.md)。

过渡期继续用 ten-dimensional-legg 做 C 板单板实车开发。独立目录 FF_Wheelleg_C/chassis 和 gimbal 从 47204cd 复制，后续单板改动需另行同步。FF_Wheelleg_MC02（喵板）后续也需迁移双板，用户回忆初次移植可能参考单板，基线待核实。

分别打开 chassis 或 gimbal，在各自目录执行 `./scripts/project.ps1 -Action build`。输出位于各自的 build/。子目录中的说明和状态文档来自单板工程，保留作基线参考。

## 双板工程文档

[迁移清单](双板迁移待办.md) · [状态](.Doc/STATUS.md) · [改动记录](.Doc/CHANGELOG.md) · [已知问题](.Doc/KNOWN-ISSUES.md) · [待办入口](.Doc/TODO.md) · [协作规则入口](AGENTS.md)

两板目录内的 `.Doc` 为单板快照。共用参考资料包括[架构与开发指南](chassis/.Doc/架构介绍与开发指南.md)、[开发注意事项](chassis/.Doc/必须做&禁止做.md)、[底盘模块说明](chassis/application/chassis/chassis.md)和[命令模块说明](gimbal/application/cmd/robot_cmd.md)。工程地图暂缓移植。

2026-12-17 · Codex 在双板 `c189ea5` 上同步单板 `47204cd` 工作区的 V15 无云台过渡参数。
