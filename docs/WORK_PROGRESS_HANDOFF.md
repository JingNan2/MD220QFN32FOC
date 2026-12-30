# 工作进度交接文档（跨设备续作指南）

> 更新时间：2026-12-29 18:05
> 适用对象：换电脑后继续本工程的人或 AI 助手。请先完整阅读本文，再读根目录 `AGENTS.md`（项目主约束）。
> 本文件位于工程目录内，随工程文件夹一起拷贝即可在新设备使用。

---

## 0. 最重要的一件事（到新设备先看这里！）

**修复代码已编译出 hex，但默认尚未烧录到 MCU Flash！**

- `User/inc/motor_param.h` 已把 `MOTOR_HALL_SECTOR_COMP_EN` 改为 `(0)`，`MDK-ARM/Objects/HallFOC_MD220.hex` / `.axf` 已于 2026-12-29 17:50 重新编译（0 Error / 0 Warning，Code=14900）。
- 当前电机之所以平稳，部分依赖之前在板子 **RAM 里在线写的临时修复**（写 `ofs=0, scale=256`、保持 `hall_step_geom_valid=1`）。
  - **一旦 MCU 断电重启，RAM 临时修复丢失**，如果 Flash 里还是旧固件，电机又会回到“d 轴电流大、相电流波动”的故障状态——这是预期现象，不要慌。
  - 换新电脑后如果板子已经断电重启过，先直接烧录新 hex，再测电机。
- **烧录方法**：用 Keil 打开 `MDK-ARM/HallFOC_MD220_optimized.uvprojx`，点 **Download（下载）**，**不要点 Debug 进在线调试**（本工程 Keil Debug 有卡死 MCU 的老毛病）。
- 烧录/重编后打开 JLinkScope，**务必点一次「载入符号」**（变量地址随编译变化）。

---

## 1. 换电脑需要拷贝什么

**强烈建议直接整目录拷贝整个工程文件夹**，新电脑当前路径为（2026-12-29 晚已迁入）：
`F:\File\YS32\Project\MD220QFN32FOC-main`（原电脑路径：`D:/project/MCU/YS32/FOC学习/MD220QFN32FOC-mainV0.2/MD220QFN32FOC-main`）

必须一起带上的子目录/文件（注意 Windows 默认可能隐藏点开头的目录）：

| 路径 | 作用 | 是否可丢 |
|---|---|---|
| `AGENTS.md` | 项目主上下文与约束（已同步最新修复与 JLinkScope 说明） | 不可丢 |
| `docs/WORK_PROGRESS_HANDOFF.md` | 本文（跨设备交接） | 不可丢 |
| `.workbuddy/memory/` | WorkBuddy 工作区记忆（`MEMORY.md` + 按日期日志）。**隐藏目录，拷贝工具别跳过它** | 建议保留 |
| `User/`、`Libraries/`、`MDK-ARM/` | 固件源码与 Keil 工程（RTT 已完全移除，工程文件 0 处引用 RTT） | 不可丢 |
| `MDK-ARM/Objects/HallFOC_MD220.hex` 和 `.axf` | 已修好几何自学习 bug 的最新编译产物 | 烧录用，重编也可再生成 |
| `PC_Tools/jlink_scope/` | 自研非侵入式示波器（纯上位机，固件零改动）及两份诊断对比 CSV | 建议保留 |
| `backup_v02_pre_rtt/`、`backup_v02_pre_geomfix/` | 改动前备份（前者是加 RTT 前的固件备份，后者是关闭几何自学习前备份） | 建议保留备查 |

注意：**WorkBuddy 的用户级记忆和个人目录配置存在原电脑的 `C:\Users\...` 下，不会随工程文件夹走**。为了让新电脑的助手无缝接手，核心状态已经全部写进本文件、`AGENTS.md` 和 `.workbuddy/memory/MEMORY.md`。在新电脑的 WorkBuddy 里用“打开文件夹”打开这个工程目录即可。

---

## 2. 今天完成的工作总结

### 2.1 非侵入式上位机 JLinkScope（已完成并实测验证）
- 位置：`PC_Tools/jlink_scope/`，说明文档：`PC_Tools/jlink_scope/README.md`。
- 背景：用户先要更好的上位机 → 试过侵入式 RTT → 用户否决并要求还原工程、做类似 SEGGER J-Scope 的**非侵入式**软件。RTT 相关代码、`User/RTT/`、`board_rttlog.*`、`PC_Tools/rtt_scope/` 已全部删除/还原，栈恢复 1KB，重编 0 Error / 0 Warning。
- 原理：
  - 固件零改动，J-Link 通过 SWD AHB-AP 后台读写 SRAM（`JLink_x64.dll` 经典非句柄 `JLINKARM_*` API；`device = Cortex-M0` + `TIF_Select(1)` + `SetSpeed(8000)` + `Connect`），CPU 不暂停、MCU 不复位。
  - `axf_symbols.py` 调 Keil `fromelf -g` 解析 `.axf` DWARF，提取全局/静态变量及结构体成员（如 `g_il.iq`）地址、位宽、有无符号（约 0.2s 解析 200+ 符号）。
  - `jlink_io.py` 单线程 `ScopeWorker` 执行所有 DLL 调用，相邻变量自动合并内存块（gap≤64B、单块≤128B），固定节拍采样并记录精确时间戳。
  - `app.py` 界面：符号搜索、电机预设、4 子图分组/叠加、倍率换算（电流默认 `409.6 counts/A`）、游标 A/B、触发捕获（精确对齐触发点）、写 `spd_ref`/`run_req`（带确认框）、录制/导出/回放 CSV（兼容 LKScope `data.txt`）。
  - `ChineseNavigationToolbar`：matplotlib 工具栏悬停提示、右侧操作提示、保存对话框标题已全部中文化（用户专门提过不要英文提示）。
- 实测性能：4 电流通道连续 12B 约 **1000Hz**（抖动 std 0.04~0.06ms）；触发捕获索引精确。
- 诊断数据文件（可直接用 JLinkScope「回放」打开）：
  - `PC_Tools/jlink_scope/diag_before_geom_fix.csv`（修复前：角度卡死跳变）
  - `PC_Tools/jlink_scope/diag_after_geom_fix.csv`（RAM 在线临时修复后：平稳）

### 2.2 算法根因定位与修复：高速无法进稳态、d 轴与相电流剧烈波动
- **现象**（1600rpm 空载，HALL_LOCK）：`g_il.id` 在 -395~+181 counts 间大幅波动（std 64.8），相电流幅值 `|I_ab|` 在 0.34~1.38A 间脉动，电角度反复卡死在精确常数 **35231** 再瞬跳约 89°，残差主频约 53Hz（基波电频率）。
- **根因**：`User/src/board_spd.c` 的 `Spd_UpdateHallGeometry()` 在启动仅 **18 个霍尔边沿、转速 ≥300rpm** 时（正处于 I-f 切闭环瞬态、转子摆动未稳），用 4 次 EMA 计算并**永久锁存**扇区偏移 `hall_step_ofs_q16` 和斜率缩放 `hall_step_scale_q8`。
  - 锁存到的 `scale_q8 = [176, 633, 222, 166, 197, 142]`（对应扇区宽 41°/148°/52°/39°/46°/33°），真实稳态扇区周期仅约 `[46, 52, 46, 45, 54, 46]` ticks（对应约 56°~67°）。
  - 1 号扇区斜率被放大 2.47 倍，`HallAngInterpRaw()` 里 `s_advance_acc_q16` 约 20 拍撞到 `DEG60-64` 钳位上限卡死不动，下个边沿跳变，电流环在错误角度下把 iq 分解出巨大 id。
- **在线验证**（仅 SWD 写 RAM，未烧 Flash）：保持 `hall_step_geom_valid=1` 阻止重学，写 `ofs=0, scale=256` 后：
  - `id`：std 64.8 → **11.6**（-39~+32）；`iq`：std 38 → **2.4**（贴合 `iq_ref`）；
  - `|I_ab|`：0.34~1.38A → **0.25~0.31A**；转速 std：12.9 → **1.88rpm**（1594~1605）；
  - 所需 `iq_ref` 从 166 降到 **110**（效率几乎翻倍）。
- **永久修复**：`User/inc/motor_param.h` 第 95 行 `#define MOTOR_HALL_SECTOR_COMP_EN (0)`；`AGENTS.md` 已同步说明；Keil 重编 0 Error / 0 Warning（hex/axf 已生成）。

### 2.3 高速换 PLL 锁相环（CSDN 129410150）的评估结论（尚未改代码）
用户问高速换博客里的“PLL 锁相环跟踪法”是否更好。已阅读全文并用实测扇区周期做仿真，结论：**不建议照搬**。
- 该文是**有感 Hall PLL**（不是无感 SMO 反电势观测器），且 Kp/Ki 必须用插值速度 `omega_inter` 算（`Ki=0.236·ω²`、`Kp≈0.687·ω`、`ωn≈0.486·ωe`）。
- 若 `hall_theta` 用 ZOH 扇区起点角（边沿才更新）：PLL 平均滞后 **-27° 电角度**，必须重标 γ/`hall_compensation`，否则 Id 暴增。
- 博客代码每个 FOC 周期跑浮点乘除 + `arm_sqrt_f32`：在 STM32F407(M4F) 没问题，搬到本工程 **Cortex-M0 @48MHz（无 FPU、无硬件除法）** 约耗 30~60µs，会挤爆 62.5µs 的 16kHz ISR 预算（3000 cycles）。
- 仿真对比（基于实测扇区周期 + 16kHz 整数 tick 量化，扣除均值比波动）：
  - 当前固定 60° 插值：误差 std **3.44°**，峰峰 **12.1°**（扇区 4 真实宽约 67°，提前到 `59.65°` 钳位后平顶死等约 5 拍）；
  - 博客 PLL 跟 ZOH 起点：std 1.9°，但有 -27° 均值滞后；
  - 博客 PLL 跟连续插值角（作后级低通滤波）：std **1.21°**、峰峰 **4.4°**（能磨平纹波，但不能消除霍尔机械安装不对称本身）。

---

## 3. 下一步计划（到新电脑后从这里接着干）

### 首选路线：离线标定 6 个扇区固定偏移/宽度（写 Flash 常量，不做运行时自学习）
霍尔安装偏差是固定机械常数，与转速基本无关。把它离线精确测出来写进 `motor_param.h`，比运行时自学习或加 PLL 都稳、都便宜。
1. **采数（用 JLinkScope，无需改固件）**：
   - 烧录新 hex 并重启，确认电机在稳态 `HALL_LOCK`（`s_state == 2`）以约 1600rpm 空载运行（电机要暖机平稳后再采）。
   - 在 JLinkScope 勾选并录制以下变量（CSV 记录原始值），采样率设 **500Hz**，录 **30~60 秒**：
     - `s_state`（只保留等于 2 的段）
     - `g_spd.speed_fb_rpm`（剔除转速波动大的样本）
     - `hall_sector_ticks[0]` ～ `hall_sector_ticks[6]`（重点是 `[1]`~`[6]`）
       - 含义：`hall_sector_ticks[state]` 是**刚结束的原始霍尔状态 `state`（1~6）**持续了多少个 PWM tick（16kHz，1 tick = 62.5µs），每次更新发生在该扇区结束时；它是瞬时值，不像 `hall_sector_avg_ticks` 带 4 次整数 EMA 的向下截断偏置。
       - 建议再交叉验证：在 1200rpm、2000rpm（或用户常用最高速）各录一段，看换算出的扇区角度偏移是否一致（验证“与转速无关”）。
2. **换算成 step 0~5 的扇区宽度与起点偏移**：
   - 状态 `state`(1..6) 对应的插值扇区序号 `step` 由 `s_step_map[state]` 给出（映射表在 `User/src/board_hall.c`，默认 `{0,0,4,5,2,1,3}`，即 `s_step_map[state]`；代码 `board_spd.c:431` 也是这样映射的：`width[BoardHall_GetStep(state)] = hall_sector_avg_ticks[state]`）。
   - 记 `W[step]` = 属于该 `step` 的霍尔状态的平均 tick 时长；`T_sum = sum(W[0..5])`。
   - 扇区 k 起点相对 `k*60°` 的真实偏移（度）：
     `offset_deg[k] = (sum_{j<k} W[j] / T_sum) * 360 - k*60`（`k=0` 时强制为 0，其它为参考基准）。
     Q16 计数：`ofs_q16[k] = round(offset_deg[k] / 360 * 65536)`（int16，允许正负）。
   - 扇区 k 真实宽度 Q16：`width_q16[k] = round(W[k] / T_sum * 65536)`，并微调最后一项使 `sum(width_q16) == 65536` 严格成立。
   - 参考量级：当前 `W` 对应 step 约 `[46,52,46,45,54,46]` 时，起点偏移大致在 ±5° 以内（`ofs_q16` 约 ±900 计数），扇区宽度约 56°~67°。
3. **代码改法（先在仿真或旁路观察验证）**：
   - 在 `HallAngInterpRaw()`（`User/src/app_stage.c` 268 行附近）与 `S3_StepToDAxis()` / `App1ms_UpdateAdvance()` 中：
     - 扇区起点 `base = step*DEG60_Q16 + hall_ofs_const_q16[step]`（正向旋转）；
     - 斜率按真实扇区宽度归一化：因为转速是均匀的，角速度对应“每 60° 平均时间 `T60 = T_last * 60 / width_last`”，或者直接用 `slope = width_q16[step] / 本扇区预估周期`，更稳的做法是用最近 2 个扇区的 `ticks/width`（每度 tick 数）平均得到角速度；
     - 上限钳位改为 `width_q16[step] - 小余量`（或直接到下一边沿由新扇区起点无缝衔接），**去掉 59.65° 硬平顶**；
     - 若支持反转（`s_interp_sign < 0`）：反转进入扇区 `step` 时起点边界是正向扇区 `step` 的**终点**（即 `base[(step+1)%6]`），幅度为 `width_q16[step]` 往负方向插值，务必在仿真里核对正反转角度连续性。
   - 新增参数放 `User/inc/motor_param.h`（如 `MOTOR_HALL_STATIC_CAL_EN`、`MOTOR_HALL_OFS_Q16_0..5` 或宏表），遵守 AGENTS.md 的 M0 红线（ISR 禁 32 位除法/浮点/64 位运算，全部预编译成常量表或移位乘法；注意带 float 的换算宏不能放进 `#if`）。
   - 编译后用 UV4 重编，确认 `0 Error(s), 0 Warning(s)` 并检查 `Code` 与 RAM 占用；上板后用 JLinkScope 对比 `id/iq/iq_ref/相电流幅值/转速 std`（改善目标参考：id std 从目前约 11.6 进一步压到 5~8 以内，iq_ref 均值下降）。

### 备选路线：纯定点 Q16 PLL 作后级滤波（仅当用户明确想试 PLL 时做）
- 输入取 `HallAngInterpRaw()` 的连续输出（**不要**用 ZOH 扇区起点，避免 -27° 平均滞后）。
- Q16 相位误差用 `int16_t err = (int16_t)(ref_q16 - pll_theta_q16);`（利用 int16 溢出自动绕回 ±180°，无需 `if (err>=PI)`）。
- 积分与相位推进全用整数乘法+右移，禁止 ISR 内 `sqrtf`/浮点：`pll_om += (KI_Q * err) >> S_KI;` `pll_theta_q16 += (int16_t)((pll_om >> S_OM) + ((KP_Q * err) >> S_KP));`（注意 `KI_Q/KP_Q` 移位与 `Te=1/16000` 合并折算，在 PC 上先用定点模型验证阻尼比 ζ≈0.7~1.0 不震荡）。
- `Kp/Ki` 在 **1ms 任务**里按滤波后的插值转速查表更新（不用 ISR 开方）；只在 `HALL_LOCK` 开启，退出闭环时复位 `pll_theta_q16` 对齐当前 `s_angle_q16`。注意 `RAMCODE1` 段大小只有 2.5KB。

### 其他遗留小项
- `board_il.c` 回灌抗饱和：已固定内部 Kc=0.5（无用户宏），算式 `*acc_q8 += (diff_q15 << 7)`（因 `acc_q8` 为 Q15×256 域，`0.5*256=128`；此前乘 128 再 >>8 误缩成 1/512 已修正）。
- `MOTOR_OCP_RECOVER_EN` 当前为 0（调参期过流锁死停机，`stop_reason=6`），`MOTOR_SOFT_OC_ENABLE=0`。量产前按需要恢复。
- 上电默认 `run_req=1`（自启 1600rpm），调试接线时注意安全。

---

## 4. 新电脑环境准备与 JLinkScope 使用要点

### 新电脑需要的软件
1. **Keil MDK ARMCC v5（AC5）**：用于编译和烧录。
   - 编译命令（Git Bash）：
     ```bash
     cd "<工程路径>/MDK-ARM"
     "D:/Soft/Keil/Keil_v5/UV4/UV4.exe" -j0 -r HallFOC_MD220_optimized.uvprojx -o build_log.txt
     tail -5 build_log.txt
     ```
     若新电脑 Keil 装在其他路径（如 `C:\Keil_v5\UV4\UV4.exe`），改命令里的 UV4 路径即可。分散加载文件固定为工程配置的 `MDK-ARM/HallFOC_MD220_ram.sct`（勿改）。
2. **J-Link 驱动（SEGGER J-Link Software）**：装上后驱动库为 `JLink_x64.dll`。
   - 工具自动查找：环境变量 `JLINK_DLL` → `D:\Soft\J-Link\...` → `C:\Program Files\SEGGER\JLink*\JLink_x64.dll`。
   - 若装在非默认位置，设用户环境变量 `JLINK_DLL` 指向完整的 `JLink_x64.dll` 路径。
3. **Python 3（建议 3.10~3.12，64 位）**，安装 `numpy` 和 `matplotlib`（Windows 官方 Python 安装包自带 `tkinter`）。
   - `start_jscope.bat` 自动按 `PYTHON_EXE` → `C:\Python312` → `%LOCALAPPDATA%\Programs\Python\Python3xx` → `py -3` → PATH（跳过 WindowsApps 微软商店占位 `python.exe`）查找带 `tkinter/numpy/matplotlib` 的解释器；失败会 `pause` 显示原因不再闪退。
   - 本机（新电脑 Win10）已装好官方 Python 3.12.10（含 tkinter/numpy/matplotlib）在 `C:\Users\Administrator\AppData\Local\Programs\Python\Python312\python.exe`，JLink DLL（`D:\Soft\J-link\JLink_V798a`）与 `fromelf.exe`（`D:\Soft\Keil`）均可自动找到，已通过 `app.py --selftest` 和真实 GUI 启动测试。
   - `fromelf.exe` 查找顺序：环境变量 `FROMELF_EXE` → 系统 PATH → `D:\Soft\Keil` / `C:\Keil_v5` / `D:\Keil_v5` / 常见 Program Files 目录。装在别处就设 `FROMELF_EXE` 指向 `ARMCC/bin/fromelf.exe`（注意 ARMCLANG AC6 目录下的 fromelf 也能解析 AC5 axf）。

### 每次用 JLinkScope 的标准动作
1. 确认 **LKScope 已关闭、Keil 不在 Debug 模式、官方 J-Scope 已关闭**（J-Link 独占）。
2. 双击 `PC_Tools/jlink_scope/start_jscope.bat`。
3. 确认上方 `.axf` 路径指向当前工程 `MDK-ARM/Objects/HallFOC_MD220.axf`（默认按相对路径自动找），点 **「载入符号」**。
4. 点 **「连接 J-Link」**（不会复位电机）→ 选预设（如 `Id/Iq 与给定`）→ **「▶ 开始采样」**。
5. 看 `Id/Iq`（直流量）用 500~1000Hz；看 `iu/iv` 交流相电流只勾这两个变量（同处连续 4 字节，采样率最高）。
