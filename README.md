# FF_Wheelleg_C · C 板双板开发目录

**底盘已启用 `CHASSIS_BOARD`，云台已启用 `GIMBAL_BOARD`。两板构建通过。用户已实测云台板收到 SBUS 数据，两板已烧录，用户已确认 CAN1 单向通信打通。上板前请查看已知问题。**

2026-12-14 过渡期继续用 ten-dimensional-legg 做 C 板单板实车开发。独立目录 FF_Wheelleg_C/chassis 和 gimbal 从 47204cd 复制，后续单板改动需另行同步。FF_Wheelleg_MC02（喵板）后续也需迁移双板，用户回忆初次移植可能参考单板，基线待核实。

分别打开 chassis 或 gimbal，在各自目录执行 `./scripts/project.ps1 -Action build`。输出位于各自的 build/。子目录中的说明和状态文档来自单板工程，保留作基线参考。

## 双板工程文档

[迁移清单](双板迁移待办.md) · [状态](.Doc/STATUS.md) · [改动记录](.Doc/CHANGELOG.md) · [已知问题](.Doc/KNOWN-ISSUES.md) · [待办入口](.Doc/TODO.md) · [协作规则入口](AGENTS.md)

两板目录内的 `.Doc` 为单板快照。共用参考资料包括[架构与开发指南](chassis/.Doc/架构介绍与开发指南.md)、[开发注意事项](chassis/.Doc/必须做&禁止做.md)、[底盘模块说明](chassis/application/chassis/chassis.md)和[命令模块说明](gimbal/application/cmd/robot_cmd.md)。工程地图暂缓移植。
