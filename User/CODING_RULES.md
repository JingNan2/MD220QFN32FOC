# Coding rules — HallFOC_MD220 (YS32MD220, sensored FOC)

1. **Knobs in macros** — 工程单位参数写 `User/inc/motor_param.h`，Q 格式与派生换算写 `User/inc/board_cfg.h`；不要在 `.c` 里散落魔法数。
2. **Runtime state** — 板级/遥测在 `g_board`，电流环在 `g_il`，速度环在 `g_spd`；Watch 优先加这三个结构 + `app_stage.c` 顶部的 volatile 变量。
3. **No HW divider in hot path** — ISR 内禁止 `/` `%`；常数除法改乘加移位，其余除法挪到 1 ms 任务；Q 格式工具在 `board_qmath.h`。
4. **ASCII comments** in new `.c/.h` code；存量中文注释改到就顺手替换。
5. **Hot functions must be `RAM_FN`** — 新增 ISR 路径函数要加 `RAM_FN`，并复核 `cycm` 预算（16 kHz = 3000 周期/拍）。
6. **Docs stay in sync** — 任何代码、参数、工程配置改动，必须同步更新 `docs/工程文档.md`（改动→章节对照见该文档 12.2，变更记录写 12.3）。硬性要求。
7. **New modules** — `User/inc` 与 `User/src` 成对新增，并加入 `MDK-ARM/HallFOC_MD220_optimized.uvprojx`。
8. **No casts inside `#if` macros** — 预处理不接受 `(int16_t)` 强转；参与 `#if` 的宏保持纯数字。
