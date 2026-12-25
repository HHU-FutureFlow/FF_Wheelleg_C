# C 板双板工程入口

**本目录 `FF_Wheelleg_C/` 是当前唯一默认的轮腿主固件工程与 Git 仓库（2026-12-25 用户明确）**：轮腿代码阅读、修改、编译、测试、调试与 Git 操作均在本目录进行。外层 `FF_Wheelleg_MC02/` 是喵板工程（暂不使用，仅喵板移植阶段启用），`ten-dimensional-legg/` 是原单板工程（除非用户明确指定，否则不再使用）。工程边界以工作区根目录 `../AGENTS.md` 的「工程使用边界」为准。

开工前阅读统一协作规则文本（托管在 [`../ten-dimensional-legg/AGENTS.md`](../ten-dimensional-legg/AGENTS.md)，**只读规则正文，勿去该单板目录开发或执行 Git**）。本文件仅作本工程导航与仓库内规则说明。**若单独克隆本仓库、上级没有 `ten-dimensional-legg/AGENTS.md`，下列「新功能开发台架优先与 debug_mode 边界规范」即为完整生效规则，必须执行。**

## 新功能开发台架优先与 debug_mode 边界规范（2026-12-25 用户制定）

适用于所有在双板轮腿（`FF_Wheelleg_C`）上开发新功能的 agent 与使用者，与外层工作区统一规则 `AGENTS.md`「代码组织与存放规范」第 7 条同源。

1. **新功能默认先在台架 `debug_mode` 构建测试**：开发新功能/新控制机制时，默认顺序为「先在 `application/debug_mode/` 下写测试代码，编进台架固件构建与仿真/实机测试 → 功能调试完成后，把正式需要的代码移植到正式工程对应业务目录（如 `application/gimbal/`、`application/chassis/` 或 `modules/`）」。正式固件用到的代码绝对不能留在 `application/debug_mode/` 里。
2. **使用者例外与改动前停顿规则（强制）**：使用者明确强调“直接在正式固件做 / 不走台架测试”时，尊重其选择直接执行，无需反复劝阻；但使用者未明确表态（不明情况）时，agent 在改动新功能前**必须先停下**，主动向使用者讲明本工作区规定的顺序（先在 `debug_mode` 构建测试、测完再移入正式固件），说明当前拟改位置属于正式还是台架，征得确认后再改。不得因使用者不了解规则而默认直接往正式固件写新功能。
3. **台架固件配置说明（防混淆）**：台架固件指 CMake 选项 `WHEELLEG_DEBUG_MODE=1`（对应源码宏 `WHEELLEG_DEBUG_MODE` / `GIMBAL_BENCH`）的构建，构建目录如 `chassis/build/bench-gimbal`、`gimbal/build/bench-gimbal`（`BENCH_TARGET=Gimbal`）、`chassis/build/bench-debug`（`BENCH_TARGET=Chassis`）。注意本工程正式与台架的 `CMAKE_BUILD_TYPE` 都是 `Debug`，`Debug` 构建类型不等于台架固件，判别看 `WHEELLEG_DEBUG_MODE`。
4. **目录边界硬验收**：调试完成必须移植出 `debug_mode/`；删掉整个 `application/debug_mode/` 目录，正式固件仍能成功编译且功能正常。

- [双板状态](.Doc/STATUS.md) · [待办](.Doc/TODO.md) · [改动记录](.Doc/CHANGELOG.md) · [已知问题](.Doc/KNOWN-ISSUES.md)
- [底盘板](chassis/) · [云台板](gimbal/) · [工程说明](README.md)
- [Codex 长期记忆](../ten-dimensional-legg/.agents/memory/codex/MEMORY.md) · [每日日志目录](../ten-dimensional-legg/.agents/memory/codex/)
