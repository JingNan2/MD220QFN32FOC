# AGENTS.md — HallFOC_MD220 V0.2（有感 FOC 工程）

> 本文件供 AI 编码助手（KimiCode 等）作为项目主上下文。改代码前先读这里的约束与约定。
> 基线日期：2026-12-29（V0.2，换了新电机，算法重构版）。
> **跨设备继续工作 / 最新进度交接**：先读 **`docs/WORK_PROGRESS_HANDOFF.md`**（含未烧录待办、JLinkScope 用法与移植、下一步离线扇区标定计划）和工作区记忆 `.workbuddy/memory/MEMORY.md`。

## 1. 硬件、工具链与编译

- MCU：YS32MD220 QFN32，**Cortex-M0 @ 48MHz，无硬件除法器、无 FPU**。
  Flash 28KB（0x08000000 起），SRAM 4KB。
- 编译器：Keil MDK AC5（ARMCC v5）。工程文件：`MDK-ARM/HallFOC_MD220_optimized.uvprojx`。
- 分散加载文件：工程固定使用 `MDK-ARM/HallFOC_MD220_ram.sct`（不是 Objects 自动生成的那个）。
  RAMCODE1 段位于 0x20000600，大小 2.5KB，ISR 热函数放这里从 SRAM 零等待执行。
- CLI 编译命令（在 MDK-ARM 目录执行，Git Bash 注意 bash 的 `type` 不是查看文件命令，用 `cat`）：
  ```bash
  cd "F:/File/YS32/Project/MD220QFN32FOC-main/MDK-ARM"
  "D:/Soft/Keil/Keil_v5/UV4/UV4.exe" -j0 -r HallFOC_MD220_optimized.uvprojx -o build_log.txt
  tail -5 build_log.txt   # 看 0 Error(s), 0 Warning(s)
  ```
- 产物：`MDK-ARM/Objects/HallFOC_MD220.hex` / `.bin` / `.axf`。
- 反汇编工具（验证热路径是否调软除法）：`"D:/Soft/Keil/Keil_v5/ARM/ARMCC/bin/fromelf.exe" -c ...axf`。
- **这不是 git 仓库**（从 GitHub 下载的 main 解压后本地演进）。做较大改动前先备份或 `git init`。

## 2. 参数入口与单位体系（最重要的代码规范）

- **`User/inc/motor_param.h` 是唯一用户参数入口**，全用物理量（A、V、PU、rpm、deg、us）。
- `User/inc/board_cfg.h` 只做宏映射与 Q 格式折算，不改控制逻辑。
- **改参数优先改 motor_param.h，不要直接改 board_cfg.h 或源码里的数字。**
- 单位速查：
  - 电流：`id_ref/iq_ref` 及 PI 输入输出用 **ADC counts**，本板 `409.6 counts/A`（±2048 ↔ ±5A），换算宏 `MOTOR_A_TO_CNT(a)`。
  - 转速：`rpm` 为**机械转速**（极对数 `MOTOR_POLE_PAIRS = 2`）。
  - 电压：`ud_q15/uq_q15` 为 Q15 电压计数，`32768 ≈ Udc/√3`；调制度上限 `BOARD_IL_PCT_MAX`（0.8 → 52428，单轴 PI 限 ±26214）。
  - 角度：Q16 电角度计数，65536 = 360°，`DEG60_Q16 = 10923`，`DEG90_Q16 = 16384`。
- 定点换算宏：`s16Q15(x)`（内部用 `32767*x` 的 float 常量表达式，编译期求值，零运行开销）、`PU16`、`DEG10`、`u16Deg`。
  **坑：带 float 的换算宏（`Q15_PU`、`PU16` 等）禁止放进 `#if` 预处理器判断**（会报 `expected a ")"`）。`BOARD_FW_ID_MAX`、`BOARD_FW_RPM_SPAN` 专门保持纯整数宏就是这个原因。

## 3. 硬件资源分配

- TIM1：三相互补 PWM（CH1/2/3），OC4 触发 ADC 注入；COMP2 → TIM1 Break 硬件过流。
- PWM：16kHz，中心对齐，`BOARD_PWM_PERIOD = 1500`，死区 0.45us ≈ 21~22 计数（宏按 float 截断为 21）。
- ADC：3 路注入，采样顺序 `JDR3=Udc(ADC_Channel_2)`、`JDR4=Iu(OPA1)`、`JDR5=Iv(OPA2)`；只采两相，`iw = -(iu+iv)`。
  零偏在 `BoardAdc_CaptureOffset()`（256 次采样）获取。
- Hall 输入：HU=PF1，HV=PF0，HW=PB9（内部上拉，状态编码 `u|(v<<1)|(w<<2)`）。
- UART：PB3，115200，非阻塞发送 CSV（`BOARD_UART_PERIOD_MS = 50`，即 20Hz）。
- 计时统计：TIM14 @ 48MHz（`tim14_dms` 每 1ms 增量，健康值恒为 48000）。

## 4. 三层时间线（控制执行位置）

1. **ADC 注入中断（16kHz）**：`ADC_COMP_IRQHandler`（ys32md220_it.c）→ `BoardAdc_IRQHandler`（board_adc.c）
   → `AppStage_OnPwmTick()`（app_stage.c）：
   - 早退条件：`run_req==0 || moe_on==0 || ocp_latched || soft_oc`；
   - `AppPwm_UpdateHallSample()`：`BoardHall_Poll` + 边沿时 `BoardSpd_OnHallEdge`；
   - `AppPwm_UpdateElectricalAngle()`：IF_RUN 累加 `s_ol_step_q8` / 闭环 `HallAngInterpRaw` + `hall_compensation` + `s_phase_adv_q16` + `s_cl_offset_q16`；
   - `BoardIl_Step(iu, iv, s_angle_q16)`（board_il.c）：Clarke/Park → **物理整定的 Id/Iq 电流 PI**（`Il_PiRaw`：`P=(BOARD_CUR_KP_Q4*err)>>4`，积分器 Q8-of-Q15 累加 `BOARD_CUR_KI_STEP_Q8*err`；系数由 `MOTOR_PHASE_R_OHM/L_MH/CUR_BW_HZ` 按 `Kp=ω·L, Ki=ω·R` 折算）→（可选）解耦前馈 → `Il_LimitVoltage` 圆域限幅 → `Il_WindupBack` 回灌差额抗饱和 → 反 Park → `BoardSvm_UsOutAB` 写 TIM1 CCR。
     （2026-12-29 起弃用旧 `BoardPi_Run` 跑电流环：旧 `>>15` 配 ADC counts 误差导致 Kp≈0.009Ω、带宽仅几 Hz，电流跟不上转速引发过流。`BOARD_PI_ID/IQ_KP/KI` 宏已删除。）
   - **ISR 里不更新 id_ref/iq_ref**（由 1ms 任务写好后只读）。
2. **1ms 任务**：主循环检测 `ms_flag`（SysTick 置位）→ `AppStage_On1ms()`，顺序：
   `ServiceUdc` →（SoftOc 默认编译关闭）→ `UpdateClocks` → `UpdateHall` → `BoardSpd_On1ms` → `UpdateAdvance` → `UpdatePhaseAdvance` → `RampClOffset` → IF_RUN 计时 → `UpdateOl` → `CalUpdate` → handoff 斜坡（`App1ms_UpdateHandoff`）→ `ServiceStall` → `ServiceZeroSpd` → `ServiceState`（正常跑速度环 + `S5_TryHandoff`，异常进 `ServiceFault`）→ `App1ms_UpdateCurrentRefs`（算 Id/Iq 给定 + `App1ms_LimitCurrentRefs` 地板/矢量限幅）。
3. **速度环**：`BoardSpd_Run` 每 1ms 调用，内部按 `BOARD_SPD_PERIOD_MS = 2` 每 **2ms** 跑一次 PI → `g_spd.iq_cmd_cnt` → `IqCmd()`。
   速度 PI 输出 = Iq 电流指令（counts），PI 实现见 `board_pi.c`：Q15，积分器 Q31（`integrator_q15`），抗饱和 `kc` 回算（`integrator += ki*err - kc*(out_temp-out)`）。

## 5. 状态机与启动/停机流程（app_stage.c）

状态 `s_state`（`AppStage_GetState()`）：
- `0 APP_STATE_IDLE`：停机，MOE 关。
- `1 APP_STATE_IF_RUN`：I-f 强拖启动（`foc_lock=0`）。
- `2 APP_STATE_HALL_LOCK`：Hall 闭环 FOC（`foc_lock=1`）。
- `3 APP_STATE_CAL`：校准模式（模拟角度 Iq 强拖，Hall 只观测不闭环，永不自动切闭环、永不自动重试）。

正常启动链（`run_req 0→1` 边沿 → `AppStage_Start()`）：
1. 进 `IF_RUN`，角度初始化为 `S3_StepToDAxis(hall step) + hall_compensation`，开 MOE。
2. 前 `MOTOR_ALIGN_MS`(300ms)：Id 斜坡 0→`MOTOR_ALIGN_ID_CNT`(220)，Iq=0，角度不转。
3. 之后 Id 保持 `MOTOR_PULL_IQ_CNT`(200) 纯 Id 强拖（`MOTOR_IF_USE_ID=1` 即 A-mode），
   开环角速度从 `MOTOR_PULL_RPM`(50) 起步：检测到运动（滤波转速 ≥10rpm 持续 200ms）后按 1000ms 斜坡爬向 `MOTOR_OL_CMD_RPM`(150)。
4. 切闭环判据（`S5_ServiceIfRun`）：`s_if_run_ms >= 300`（OL_MIN_MS）+ Hall 有效 + 方向一致 +
   `speed_abs`（与 `s_hfb_filtered` 取大）≥ `MOTOR_HANDOFF_RPM`(70) 持续 `MOTOR_LOCK_MS`(50ms) → `S5_LockSnap()`。
5. `S5_LockSnap()` 后进入 `HALL_LOCK`：
   - 保持窗口 `MOTOR_LOCK_HOLD_MS`(200ms)：期间每 ms `BoardSpd_Seed` 预置积分器；
   - Id→Iq 交接 `MOTOR_HANDOFF_RAMP_MS`(150ms)：Id 按 cos 降、Iq 按 sin 升（矢量旋转，幅值从 PULL_IQ 渐缩到 hold_iq）；
   - `hold_iq = max(PULL_IQ*spd_ref/3000, START_IQ_MIN=80)`（A-mode）；
   - OL→Hall 角度差 `s_cl_offset_q16`：|偏移| > `ANGLE_SNAP_Q16`(12000≈66°) 直接 snap 归零，否则在 1ms 里以 164/ms 斜坡归零（让电角度确定性收敛到 Hall 轴）。
6. 掉锁回退：Hall 冻结/超时（`S5_HallLost`：6 倍最后边沿周期且无新边沿）或 Hall invalid → `S5_UnlockToOl()` 回 IF_RUN 重来；堵转（<60rpm 持续 500ms）第 1/2 次回 I-f，第 3 次停机（`FAULT_STALL`，`stop_reason=5`）。

停机路径：`spd_ref=0` 表示停机指令——先在速度环自然刹车，降到 `< MOTOR_STOP_DETECT_RPM`(30rpm) 后在 `MOTOR_STOP_RAMP_MS`(200ms) 内把 Id/Iq 向量斜坡到 0，再 `S3_StopSafe()` 关 MOE、`run_req=0`、`stop_reason=7`。IF_RUN 期间收到 `spd_ref=0` 则对齐结束后直接停机，不强拖启动。

## 6. Hall 与测速子系统

- **Hall 顺序映射**：`board_hall.c` 的 `s_step_map[7]`（默认 `{0,0,4,5,2,1,3}`），上电从 Flash `0x08006E00` / 下一页双槽记录加载学习序列（magic `0x48414C4C`）。手转学习模式宏 `MOTOR_HALL_UART_ONLY=1`（学满 3 圈存 Flash，同时禁止驱动）。
- **边沿滤波**：单 bit 相邻跳变立即接受（不延迟角度）；0/7 或非相邻状态连续 3 次（3 个 PWM 拍）才接受并报 `hall_seq_err_cnt`。
- **角度插值**（`HallAngInterpRaw`）：
  - 扇区起始角 = `step*10923 + hall_step_ofs_q16[step]`（几何补偿开启时）；
  - 高速（扇区边沿间隔 4~64 tick，约 1250rpm 以上）用查找表 `s_hall_slope_q16[61]`（按前后两周期平均消量化误差）+ 当前扇区斜率 `hall_step_scale_q8`；
  - 低速/首边沿：置 `s_advance_dirty`，在 1ms 任务用 `BoardQ_RecipQ20` 倒数算斜率；
  - 插值方向 `s_interp_sign` 由 step 前进/后退实时判定（支持正反转同一套映射），插值幅值钳在 ±(10923-64) 内防止跨扇区乱跑。
- **Hall 零位与超前角**：
  - `hall_compensation`（默认 16857 Q16 ≈ 92.7°）= 唯一零点偏移（已合并原 -120°/-90° 坐标偏移）；
  - `hall_adv_deg10`（0.1° 单位，硬限幅 0~30°，当前默认 0）随转速在 `MOTOR_HALL_ADV_REF_RPM`(3000) 线性达到最大，8ms 低通；正反转按带符号速度自动变正负。
- **分扇区几何自学习**（**默认已关闭**：`MOTOR_HALL_SECTOR_COMP_EN = 0`）：原逻辑在 ≥18 边沿且转速 ≥300rpm 时用 4 次 EMA 扇区持续时间算 `hall_step_ofs_q16` 和 `hall_step_scale_q8` 并永久锁存。因触发太早（切闭环瞬态角度未稳）曾学出 148°/33° 的极端扇区宽度并锁死，造成角度卡死跳变。关闭后固定每扇区 60° 插值（若日后重开需加稳态速度判据和宽度合理性校验）。
- **测速**（`board_spd.c`）：
  - 6 边沿环形窗存 dt，1ms 里更新 rpm（用 `BoardQ_RecipQ20` 免除法）；
  - **低速（< detune 500rpm）只用最新 2 个边沿**，把窗口延迟从 ~150ms（@200rpm）降到 ~50ms，防速度环极限环振荡；
  - 跳变钳位 ±100（高速 ±25%）、EMA(3旧+1新)/4、300ms 无边沿超时清零窗口并按 3/4 衰减；
  - `speed_fb_rpm` 带正负号（正 = dir_inv 选定方向），`dir_inv` 不镜像 Hall 映射，只翻转给定/Iq 符号。

## 7. 限幅、保护、故障码

- 速度 PI 输出限幅：驱动方向上限 `BOARD_SPD_IQ_MAX = ISET_MAX_CNT`（默认 1.0A≈327 counts，800→3200rpm 线性减 40），刹车方向 `-MOTOR_SPD_IQ_BRAKE_CNT`(120)。
- `IqCmd_Limit`：`speed_abs < BRAKE_MIN_RPM`(500) 且 `spd_ref>0` 时禁止反方向刹车 iq（置 0）。
- `App1ms_LimitCurrentRefs`（1ms）：
  - 驱动电流地板 `ISET_MIN_A`（0.5A≈102 counts）：只在 `spd_ref>0 && HALL_LOCK && spd_en && speed_abs < 80rpm && iq` 不反向时生效；
  - 矢量上限：用 `max + 3/8*min` 近似幅值，超 `ISET_MAX_CNT` 时按比例同缩 Id、Iq。
- 保护一览：
  - 硬件 OCP：COMP2（阈值 `MOTOR_SHORT_VREF_N8` 档 n/8 Vref，滤波 96）→ TIM1 Break 立即封 MOE。**当前 `MOTOR_OCP_RECOVER_EN=0`（调参期过流即停机锁死，`stop_reason=6`）**；改回 1 时自动重试，80ms 确认恢复，最多 5 次（连续健康 1s 清零计数），超限停机 `stop_reason=2`。
  - 软件 OC：`MOTOR_SOFT_OC_ENABLE=0`（当前关闭）。
  - Udc：OVP 28V / 恢复 27V，LVP 10V / 恢复 11V，持续 5ms 触发，恢复后稳定 200ms 清除；`MOTOR_UDC_AUTO_RESTART=1` 时自动恢复 `run_req=1`（仅 `spd_ref>0` 且非 CAL）。
- 故障码 `fault_code` / `stop_reason`：
  - `FaultCode_t`：0 无，1 OCP_HW，2 OCP_SW，3 HALL_LOST，4 ISR_OVF，5 RETRY_LIMIT，6 OVP，7 LVP，8 STALL。`fault_flags` 为历史位图，恢复不清。
  - `stop_reason`：1 软 OC，2 OCP 重试超限，3 OVP，4 LVP，5 堵转，6 OCP 锁定，7 零速停机，8 校准模式停止。

## 8. 电流环解耦前馈（当前关闭）

`MOTOR_DECOUPLE_EN = 0`。开启后每 1ms 按实测 Udc 计算 `ωe·Lq`、`ωe·Ld` 的 Q16 系数（不含反电动势 ψ 项），
ISR 里 `ud_ff = -ωe·Lq·iq`、`uq_ff = +ωe·Ld·id`，独立限 ±8192，带 1/8 速率平滑滤波，关闭使能后滤波衰减到 0。
**Ld/Lq（当前 4.4mH）未实测标定，确认相电感前不要打开。**

## 9. 串口 CSV 格式（`board_uart.c`）

正常模式（`angle_mode==0`），50ms 一行，**共 28 列**（源码注释只写到 ffl，漏了最后两列）：

```
ms, run, lock, hfb, iqref, iqfb, id, uq, sref,
ovf, cycm, hall, edge, ocnt, t14, jps, st, sen, moe, ocp, soc, sr, ioc, ph, flt, ffl, hin, hs
```

| 列 | 含义 |
|---|---|
| ms, run, lock | 运行 ms 时间戳，`run_req`，`foc_lock`（闭环=1） |
| hfb | 反馈转速（带符号 rpm） |
| iqref, iqfb, id | 实际下发的 iq 给定（ADC counts）、iq/id 反馈（counts） |
| uq | q 轴电压 Q15（`32768 ≈ Udc/√3`） |
| sref | 目标转速 `spd_ref` |
| ovf, cycm | ISR 超时标志、ISR 峰值周期数（预算 3000 = 16kHz） |
| hall, edge | `hall_valid`、最近边沿间隔 ms |
| ocnt, t14, jps | ISR 超时累计次数、TIM14 每 ms 增量（应恒 48000）、每 1ms 内 PWM 拍数（16kHz 应恒 16） |
| st | 状态机：0 IDLE / 1 IF_RUN / 2 HALL_LOCK / 3 CAL |
| sen, moe, ocp, soc | spd_en、moe_on、ocp_latched、soft_oc |
| sr, ioc, ph | stop_reason、软过流峰值电流、相号 |
| flt, ffl | fault_code、fault_flags |
| hin, hs | Hall invalid 标志、当前 Hall 原始状态(1~6) |

校准模式（`angle_mode==1`）14 列：`ms,st,sim,hraw,diff,ediff,zero,hdir,hedges,iqref,iq,id,ud,uq,res`。

**判读注意**：`iqfb/id` 在 50ms 采样下会对电频率混叠，单看跳变正常，看 `uq` 稳定性和 `hfb` 才准。
`cycm` 接近或超过 3000（`ovf=1` 或 `ocnt` 增长）说明 ISR 超预算。

## 10. Watch 常用变量与默认上电行为

- **上电默认**：`run_req = 1`（自启！）、`MOTOR_CONTROL_MODE = SPEED` → `spd_en = 1`、`spd_ref = 1600rpm`、
  `dir_inv = 0`、`iq_ref = 120`（手动模式用）、`hall_adv_deg10 = 0`。换新电机首测建议先把 `run_req` 默认改 0。
- 运行时可在 Watch 改：`run_req`、`spd_en`（0=手动电流模式 iq_ref，1=速度环）、`spd_ref`、`dir_inv`、`iq_ref`、`eang_ofs` 不存在（用 `hall_compensation`）、`hall_adv_deg10`。
- 观测：`g_il.id/iq/id_ref/iq_ref/ud_q15/uq_q15`、`g_spd.speed_fb_rpm/iq_cmd_cnt`、`s_state`（或 `AppStage_GetState()`）、`g_board.hall_state/moe_on/ocp_latched/udc_raw/isr_cyc_max`、`fault_code/stop_reason/udc_fault`、`cal_zero_coarse_q16`。

## 11. M0 与 RAM 约束（改代码红线）

- **16kHz ISR（`AppStage_OnPwmTick` → `BoardIl_Step` 调用链）禁止**：
  - 任何 32 位除法/取余（AC5 常量除法也不会折叠！写乘加移位或 Q20 倒数 `BoardQ_RecipQ20`，放 1ms 任务）；
  - 64 位乘法/除法（参考 `Ol_RpmToStepQ8` 那种 64 位除法只能在 1ms 任务）；
  - 调用不在 RAMCODE1 段的函数（单次 RAM→Flash 跳板实测 80~100+ 周期）；
  - 整数开方（`Il_LimitVoltage` 只在合成电压超限圆时才跑一次位迭代 sqrt，正常不进该分支）。
- 新增 ISR 热路径函数标 `RAM_FN`（`BOARD_ISR_IN_RAM=1` 时放 RAMCODE1，容量 2.5KB，满了链接报错要腾段）；启动/校准等一次性代码故意留在 Flash 省 RAM。
- `RAM_FN` 的 static 函数若在文件内被 Flash 函数调用没问题，但确认热调用链都落在 RAM 段；改完用 fromelf 反汇编验证 `BL __aeabi_` 不存在于热路径。
- Keil 在线 Debug 卡死是老问题（J-Link 接上即死、拔插恢复）：与 `RAM_FN` 段调试/断点有关，优先靠串口 CSV + Watch 短时采样，不要依赖全速跑长断点。

## 12. 已知注意事项 / 待验证点

1. **文档部分滞后**：`docs/FOC控制流程与代码对应说明.md` 里写“默认电流模式 `spd_en=0`”与实际（默认速度模式 `spd_en=1`）不符，提到的 `MOTOR_HALL_LEAD`、`MOTOR_HALL_OFS_Q16`、`MOTOR_SVM_OFS_DEG` 宏已不存在；`board_pi.c` 头注释写速度环 100Hz 实际 500Hz。以源码为准。
2. **低速 iq 地板门槛**：`ISET_MIN` 地板只在转速 `<80rpm` 生效，100~250rpm 区间若 PI 输出过低可能漏速；观察 iqref 是否跌破维持摩擦所需值。
3. **Hall 几何自学习已默认关闭（`MOTOR_HALL_SECTOR_COMP_EN = 0`，2026-12-29）**：原先 ≥18 边沿/≥300rpm 的瞬态自学习曾锁存错误扇区宽度导致角度卡死、Id/相电流剧烈波动。关闭后固定 60° 扇区插值。注意：**该修复生成的 hex 需用 Keil Download 烧录才持久生效**（尚未烧录时，板子一旦断电重启会回到 Flash 里的旧逻辑）。高速残余角度纹波（实测扇区宽 56°~67° 不等）计划用“离线标定 6 扇区固定偏移/宽度”改进，详见 `docs/WORK_PROGRESS_HANDOFF.md`。
4. **速度环参数按 2ms 周期给，尚未在本新电机全速域整定**：`MOTOR_SPD_KP_PU=0.12`、`KI_PU=0.003`、detune(<500rpm)/2，配合 iq slew=6/2ms、前馈 50。新电机换惯量后低速 200~300rpm 可能振荡或漏速，整定顺序先 PI 后前馈。
5. 新电机 Hall 零位 `MOTOR_HALL_COMPENSATION=16857`：若换了 Hall 安装或电机型号需用 `MOTOR_CAL_MODE_EN=1` 校准模式重新确认（看 `cal_zero_coarse_q16`），或按 `board_cfg.h` 注释调法让 `ud_q15≈0`。
6. `tim1_pwm_io_off_example.c` 是根目录参考文件，不在 Keil 工程编译列表内。
7. **2026-12-29 过流修复后待台架验证**：新电流环 PI（Rs=1.5Ω、L=4.4mH、BW=250Hz 起步估计值）；`MOTOR_IF_STALL_EXEMPT_MS=2000`（IF_RUN 前 2s 不做堵转重对齐，解决原先每 600ms 反复重对齐问题）。台架复测正常后记得手动把 `MOTOR_OCP_RECOVER_EN` 按需恢复。

## 13. 非侵入式上位机 JLinkScope 与跨设备交接（2026-12-29 新增）

- 位置：`PC_Tools/jlink_scope/`（纯上位机 Python 工具，**固件零改动、无 RTT**）。RTT 侵入式方案已完全撤销，工程已还原并通过重编（0 Error / 0 Warning）。
- 原理：J-Link SWD AHB-AP 后台直接读写 SRAM（`JLink_x64.dll` 经典 `JLINKARM_*` API，不复位 MCU、不暂停 CPU）；用 ARMCC `fromelf -g` 解析 `.axf` DWARF 自动获取全局/static 变量与结构体成员地址。
- 启动：`PC_Tools/jlink_scope/start_jscope.bat`（按 `PYTHON_EXE` → `C:\Python312` → `%LOCALAPPDATA%\Programs\Python\Python3xx` → `py -3` → PATH 非商店占位 `python` 顺序找能通过 `tkinter/numpy/matplotlib` 导入的解释器；报错或找不到都会 `pause` 不闪退）。新电脑（2026-12-29 起）工程在 `F:\File\YS32\Project\MD220QFN32FOC-main`，已装官方 Python 3.12.10 于 `C:\Users\Administrator\AppData\Local\Programs\Python\Python312\python.exe`（含 numpy/matplotlib/tkinter）。详细说明见 `PC_Tools/jlink_scope/README.md`。
- 路径自适应：`.axf` 默认按相对脚本目录定位 `../../MDK-ARM/Objects/HallFOC_MD220.axf`（换电脑不用改）；`fromelf.exe` 查找顺序为环境变量 `FROMELF_EXE` → PATH → 常见 Keil 目录；`JLink_x64.dll` 查找顺序为环境变量 `JLINK_DLL` → `D:\Soft\J-Link` → `C:\Program Files\SEGGER\JLink*`。
- 使用纪律：连接前**退出 LKScope、Keil Debug、官方 J-Scope**（J-Link 独占；本工程 Keil 在线 Debug 还容易卡死 MCU）。**每次重新编译或烧录后，必须点「载入符号」刷新地址**。
- 写变量能力：界面可直接改 `spd_ref`、`run_req`（有确认框）；底层 `jlink_io.py` 支持任意变量读写（之前用它在 RAM 里临时写 `ofs=0, scale=256` 在线验证了几何自学习根因，断电即失效）。
