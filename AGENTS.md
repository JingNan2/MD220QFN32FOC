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
- UART：正常 FOC 不使用串口（调试用 jlinkscope/SWD）。`board_uart.c/h` 仅保留 `BoardUart_Init` / `BoardUart_PutChar` / `BoardUart_PutStr` 接口，无任何调用方，链接时被完全剔除。
- 计时统计：TIM14 @ 48MHz（`tim14_dms` 每 1ms 增量，健康值恒为 48000）。

## 4. 三层时间线（控制执行位置）

1. **ADC 注入中断（16kHz）**：`ADC_COMP_IRQHandler`（ys32md220_it.c）→ `BoardAdc_IRQHandler`（board_adc.c）
   → `AppStage_OnPwmTick()`（app_stage.c）：
   - 早退条件：`run_req==0 || moe_on==0 || ocp_latched || soft_oc`；
   - `AppPwm_UpdateHallSample()`：`BoardHall_Poll` + 边沿时 `BoardSpd_OnHallEdge`；
   - `AppPwm_UpdateElectricalAngle()`：IF_RUN 累加 `s_ol_step_q8` / 闭环 `HallAngInterpRaw` + `hall_compensation` + `s_phase_adv_q16` + `s_cl_offset_q16`；
   - `BoardIl_Step(iu, iv, s_angle_q16)`（board_il.c）：Clarke/Park → **物理整定的 Id/Iq 电流 PI**（`Il_PiRaw`：`P=(cur_kp_q4*err)>>4`，积分器 Q8-of-Q15 累加 `cur_ki_q8*err`；运行时全局 `cur_kp_q4`/`cur_ki_q8` 默认取 `BOARD_CUR_KP_Q4`/`BOARD_CUR_KI_STEP_Q8`，由 `MOTOR_PHASE_R_OHM/L_MH/CUR_BW_HZ` 与参考母线 `MOTOR_UDC_NOM_V` 按 `Kp=ω·L, Ki=ω·R` 折算，Web 可实时改）→（可选）解耦前馈 → `Il_LimitVoltage`（RAM_FN）圆域限幅 → `Il_WindupBack` 回灌差额抗饱和 → 反 Park → `BoardSvm_UsOutAB` 写 TIM1 CCR。2026-12-29 台架验证：`MOTOR_CUR_BW_HZ=80.0f`、`MOTOR_UDC_NOM_V=24.0f`（KP_Q4=204, KI_STEP_Q8=70）在 24V 母线下消除了旧 250Hz/12V 参数导致的约 1kHz、±1.2A 自激振荡；1000/1500rpm 下解耦开启使 `id` std 降约 20%。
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

- **Hall 顺序映射与双模式自学习**（2026-12-29 完善，全走 jlinkscope/Web SWD，无串口参与）：
  - `s_step_map[7]`（下标霍尔状态 1..6 → step 0..5，默认 `{0,0,4,5,2,1,3}`），规范顺序编码 `packed` 的 6 个 nibble 为正向 step 0..5 对应的霍尔状态，约定 **nibble0=1**（默认正向序列 `1→5→4→6→2→3`，`packed=0x326451`）。
  - **自学习宏集中在 `motor_param.h`「霍尔顺序自学习配置」区，按三层选择**：
    1. **总开关 `MOTOR_HALL_LEARN_EN`**（默认 `1`）：`0`=关闭自学习（普通电机固件，上电 `run_req=1` 自动闭环自启动，自学习启动被固件拒绝报 `HALL_LEARN_ERR_MODE_OFF`）；`1`=开启自学习（上电 `run_req=0` 待命）。运行时只读镜像 `g_hall_learn_en`。
    2. **启动方式 `MOTOR_HALL_LEARN_START_MODE`**（仅 `EN=1` 有效）：`MOTOR_HALL_LEARN_START_WEB`(1，默认)=Web 上位机调试，上电待命，在 Web 自学习界面点开始才开始并实时显示结果；`MOTOR_HALL_LEARN_START_POWERON`(2)=直接上电自学习（脱机），上电延时 `MOTOR_HALL_LEARN_AUTO_DELAY_MS`（默认 2000ms）后自动按第 3 层方式自学习一次（若此时已正常转或收到手动 `cmd` 则不触发），学完停机、顺序留 RAM 并按 `MOTOR_HALL_LEARN_AUTO_SAVE_FL` 写 Flash。运行时镜像 `g_hall_learn_web_dbg`（1=Web，0=上电自动）。
    3. **学习方式 `MOTOR_HALL_LEARN_METHOD`**：`MOTOR_HALL_LEARN_METHOD_HAND`(1)=手抓（关桥手拨转子，默认方向宏 `MOTOR_HALL_LEARN_HAND_DIR` ±1）、`MOTOR_HALL_LEARN_METHOD_IF`(2，默认)=通电强拖（Id 定位 `MOTOR_HALL_LEARN_ALIGN_MS/ALIGN_ID` → 慢拖 `MOTOR_HALL_LEARN_RPM/PULL_IQ` → 模板闭环后连续确认 `MOTOR_HALL_LEARN_LAPS`(3) 圈，含回弹撤销/去抖/超时/硬件故障锁死停机，绝不走 OCP 自动重试）。状态机 `APP_STATE_LEARN`(4)。
    - 派生宏 `MOTOR_HALL_LEARN_MODE`（`EN=0` 时为 0，否则等于 `METHOD`）与 `MOTOR_HALL_LEARN_WEB_DEBUG` 由上面三层自动算出，无需手改。默认写 Flash 是否连带存零偏/几何由 `MOTOR_HALL_LEARN_SAVE_COMP_FL`（默认 0 只存顺序；6 扇区自学习写 Flash 时强制 `include_comp=1`）决定。
  - **6 扇区宽度自学习（5.2b 节 `MOTOR_HALL_SEC_LEARN_EN/RPM/REVS`，默认开，1000 rpm、12 电周期）**：闭环 FOC 测真实 16kHz 边沿宽度（不用手抓/150rpm I-f 慢拖计时，避免转速摆动误差），不再依赖宏里本机样品的静态 `ofs` 表。引擎在 `app_stage.c`（`SecLearn_*`，纯 1ms/Flash 函数，不占 RAMCODE1），边沿采集计数在 `board_spd.c`（`hall_sec_cap_*`，开采集后首间隔半途扇区丢弃以保证对齐真实扇区起点且各 step 样本数严格相等），C 内用 16 步移位减法算 Q16 比例（无运行时除法/64 位除法），按 `B[k]=round(65536*cumW/sumW)` 得 `ofs[k]`，强制 `ofs[0]=0` 且总宽严格 65536，校验每扇区宽度在 `[40°,80°]`（7282..14564 Q16）才在关中断临界区更新 `hall_step_ofs_q16/scale_q8` 并置 `hall_sector_comp_en=1`；不通过则报 `g_hall_sec_err=10`（`HALL_LEARN_ERR_SEC_GEOM`）并停机不改表。
    - 触发：① 相序自学习成功且 `MOTOR_HALL_SEC_LEARN_EN=1` 时自动接续（`g_hall_learn_phase=7` 表示相序已成、正在扇区自学习，写 Flash 全完才转 `5`）；② 单独运行（不要求 `MOTOR_HALL_LEARN_EN=1`，用当前 RAM 相序），写 `g_hall_sec_cmd=1`（测宽+停机写 Flash，同时存 `include_comp=1` 含当前零偏/相序，flags bit1=1）或 `=2`（仅写 RAM），写 `0` 中止。Web 自学习弹窗扇区表下方有“6 扇区自学习 + 存 Flash / 仅 RAM”按钮和目标转速输入框（`hall_learn_action` 的 `action="sector_learn"`）。
    - 结果变量：`g_hall_sec_phase`（0空闲/1稳速/2采集/3写Flash/4完成/5失败）、`g_hall_sec_err`（复用 HALL_LEARN_ERR_*，新增 10 扇区超差、11 任务忙）、`g_hall_sec_progress`、`g_hall_sec_rpm`、`g_hall_sec_ticks[6]`。所有结束路径均保持停机（`run_req=0`、`moe_on=0`）并恢复原 `spd_ref`/`spd_en`。
    - **上电加载优先级**：Flash V2（`include_comp=1`）里的 `ofs/scale` 先过 `Hall_GeomWordsValid()`（宽 [40°,80°]、scale [100,420]、宽度总和 65536），通过且 flags bit1=1 则采用 Flash 学到的本机扇区几何；否则回退 `BoardSpd_ClearHallGeometry()` 的宏默认表（已删除 `BoardSpd_Init` 中宏表强制覆盖 Flash 的代码，防止抹掉每台电机自学习结果）。
  - 触发变量：`g_hall_learn_cmd`（`1` 启动、`0` 运行中写入即中止、`10` 应用 `g_hall_learn_packed` 到 RAM、`11` 应用并写 Flash V2、`12` 从 Flash 重读、`13` 恢复默认到 RAM）；`g_hall_learn_sel_mode`（本次方式选择：`0` 跟随宏 `g_hall_learn_mode`，`1` 强制手抓、`2` 强制通电，Web 下拉框可现场切换不必改宏）；采集器第 1 圈模板闭环即写 `g_hall_learn_packed` 供实时预览，满圈验证后提交。状态 `g_hall_learn_phase`（0空闲/1ALIGN/2SPIN/3HAND/4SAVE/5DONE/6FAIL/7扇区宽度自学习中）、`g_hall_learn_err`、`g_hall_learn_laps`、`g_hall_learn_edges`、`g_hall_learn_auto_save`、`g_hall_learn_save_comp`。
  - Flash 双槽：`0x08006E00`（`HALL_SLOT0`）和下一页 `0x08006F00`，按 `seq` 递增取最新；**V2 记录 19 字（76B）** 同时存 `packed` + `hall_compensation` + `hall_step_ofs_q16[6]` + `hall_step_scale_q8[6]` + `flags`（bit0 含补偿、bit1 `hall_sector_comp_en`）+ 和校验，兼容读取旧 V1（5 字）。**严禁带桥（`moe_on!=0`）写 Flash**，固件 `BoardHall_SaveFlash` 硬检查拒绝。修改 `s_step_map` 后必须调 `BoardSpd_RebuildHallMap()` 重建测速邻接表。
  - **Keil 重新烧录提示**：Flash 槽位在最后两页，Keil Flash Download 应选 **Erase Sectors（扇区擦除）**，全片擦除会抹掉已存自学习结果。
- **边沿滤波**：单 bit 相邻跳变立即接受（不延迟角度）；0/7 或非相邻状态连续 3 次（3 个 PWM 拍）才接受并报 `hall_seq_err_cnt`。
- **角度插值**（`HallAngInterpRaw`）：
  - `hall_sector_comp_en=1`（当前默认，见下方分扇区几何补偿）：扇区起点正向取 `S3_StepToDAxis(step)`、反向取上边界 `S3_StepToDAxis(step+1)`；斜率 `s_advance_q16` 按最近 2 个已完成扇区的“真实 Q16 角度宽度之和 ÷ 实际耗时 tick 之和”（用 `BoardQ_RecipQ20` 计算，无运行时除法）得到 Q16/tick 角速度；插值幅值钳在当前扇区真实宽度 `s_cur_width_q16-32` 内（无固定 59.65° 平顶、边沿跳变 <0.4°）。边沿辅助计算在 Flash（`HallSectorWidthQ16`/`HallLegacySlopeAtEdge`/`AppPwm_UpdateLearnCalAngle` 均不占 RAMCODE1）。
  - `hall_sector_comp_en=0`（旧算法 A/B 对照）：扇区基点 `step*10923`，高速（4~64 tick）查表 `s_hall_slope_q16`，其余走 1ms `DEG60/period` 斜率，固定钳位 ±(10923-64)。在实测扇区不等宽的本机上会产生约 ±9° 锯齿角误差与平顶卡死。
- **Hall 零位与超前角**：
  - `hall_compensation`（默认 16857 Q16 ≈ 92.7°）= 唯一零点偏移（已合并原 -120°/-90° 坐标偏移）；
  - `hall_adv_deg10`（0.1° 单位，硬限幅 0~30°，当前默认 0）随转速在 `MOTOR_HALL_ADV_REF_RPM`(3000) 线性达到最大，8ms 低通；正反转按带符号速度自动变正负。
- **分扇区几何补偿（静态宏表 + 运行时开关）**：固件内旧 `Spd_UpdateHallGeometry` 瞬态自动锁死逻辑已删除。2026-12-29 22:47 实测本机 1000rpm 稳态 6 扇区 tick（step 0..5）为 `[75,86,76,73,87,75]`（真实宽度约 57.2°~66.4°，非等宽 60°），这是关解耦后相电流仍畸变（3 次谐波约 40%）的根因。现 `MOTOR_HALL_SECTOR_COMP_EN` 默认 `(1)`，宏表 `MOTOR_HALL_STEP_OFS_Q16 = {0,-509,508,138,-649,507}`（对应默认霍尔映射；改霍尔顺序映射需重测或置 0）。`BoardSpd_ClearHallGeometry` 与 `BoardSpd_Init` 上电默认加载该宏表且不被旧 Flash V2 几何记录覆盖；运行时仍可写 `hall_sector_comp_en=0/1` 在 Web 在线做新旧算法 A/B 对比。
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

## 8. 电流环解耦前馈

编译宏 `MOTOR_DECOUPLE_EN = 1`（`motor_param.h` 3b 节）编入解耦代码；电感统一引用 3 节唯一的 `MOTOR_PHASE_L_MH`（原 `MOTOR_LD_MH`/`MOTOR_LQ_MH` 已删除，表贴电机 Ld≈Lq 不重复维护）。
每 1ms 按实测 Udc（`g_board.udc_raw`）计算 `ωe·Lq`、`ωe·Ld` 的 Q16 系数（**只补交叉耦合项，不含反电动势 ψ 项**），
ISR 里 `ud_ff = -ωe·Lq·iq`、`uq_ff = +ωe·Ld·id`，独立限 ±8192，带 1/8 速率平滑滤波。
为节省 `RAM_HOT`（`RW_IRAM2` 上限 0x700）空间，计算/滤波/累加主体放在 Flash 子函数 `Il_DecoupleStep`（`RAM_FN`），`BoardIl_Step` 内仅一行调用。
**运行时 A/B 开关（默认关闭）**：全局 `volatile uint8_t decouple_user_en` 默认初值改为 **0**（`board_il.c` 显式写 `= 0u`，不再跟 `MOTOR_DECOUPLE_EN` 自动开启）。`App1ms_UpdateCurrentRefs` 仅在 `decouple_user_en!=0` 且 `run_req!=0`、霍尔闭环锁相（`APP_STATE_HALL_LOCK`）、`hall_valid`、`moe_on` 且无软/硬过流时把 `g_il.decouple_en` 置 1；Web「电机控制」卡片有“d/q 解耦前馈”勾选框与 `ud_ff/uq_ff` 实时显示，可随时手动开启做 A/B 无需重烧。**2026-12-29 台架结论（1000/1500rpm、24V、PI 80Hz）**：虽然平均 id 误差略小，但开启后 `iq` 波动 std 从约 0.013 涨到 0.023~0.027 A（翻倍）、`uq` 波动 std +19%、相电流二阶差分毛刺增大，用户观察相电流波形明显变差。原因：前馈乘的是含纹波的实测 `iq/id`（而非给定），且 0.5ms（约 320Hz）滤波有相位滞后，直流部分又被积分器抵消（PI 输出 `ud_pi` 均值从约 -482 被顶到约 +110 q15），交流段反而注入扰动。故默认关闭，仅保留作手动试验。电感统一取 `MOTOR_PHASE_L_MH`（当前 4.0mH；实测稳态 ud 反推约 4.0mH）。

## 9. 串口 CSV 格式（已停用，仅留历史参考）

**当前固件正常 FOC 已无任何 UART 打印/调用**，`board_uart.c` 只保留 `BoardUart_Init` / `BoardUart_PutChar` / `BoardUart_PutStr` 接口且链接后被剔除。下表为早期版本的 CSV 列定义，仅作历史参考：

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

- **上电默认**：`run_req` 初值取决于自学习总开关——只要 `MOTOR_HALL_LEARN_EN != 0` 就是 `0`（上电待命不自动闭环，避免正常启动抢在自学习前面）；当 `MOTOR_HALL_LEARN_EN == 0`（关闭自学习）时恢复 `run_req = 1` 上电自启。`MOTOR_CONTROL_MODE = SPEED` → `spd_en = 1`、`spd_ref = 1000rpm`（目标转速安全上限 `MOTOR_SPD_REF_MAX_RPM` 默认 `2000` rpm：1ms 任务硬钳位 `±上限`，手动 `iq_ref` 也硬钳到 `±BOARD_ISET_MAX_CNT`≈409 counts，超限写入自动拉回）、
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
- 写变量能力：界面可直接改 `spd_ref`、`run_req`（有确认框）；底层 `jlink_io.py` 支持任意变量读写。
- **Web「霍尔自学习 / 补偿」面板**（顶栏按钮打开模态窗口，后端新增 `/api/ui` 命令 `hall_learn_info` / `hall_learn_action`）：
  - 顺序自学习：触发/中止手转或通电自学习，实时显示圈数/边沿/候选顺序箭头图，手动输入顺序（如 `1,5,4,6,2,3`）生成 `packed`，应用到 RAM 或写入 Flash（写前强制停机并等转速≤30rpm）。
  - 角度核对：实时显示控制电角度 `dbg_angle_q16`、原始霍尔插值角 `dbg_hall_raw_q16`、补偿后霍尔角 `dbg_hall_angle_q16` 及差值曲线、`ud_q15`、CAL `cal_zero_mean_q16` 均值（ISR 环绕安全累加，`cal_zero_n` 计数）、6 扇区实测宽度表与运行时 `hall_sector_comp_en` 开关。
  - 自动生成补偿参数：后台线程跑 `zero_coarse`（CAL 强拖粗零偏）/ `ud_fine`（闭环在线扫 `hall_compensation` 使均值 `ud_q15≈0`，可正反向平均）/ `geometry`（稳态宽度生成 `ofs/scale`）/ `full_auto`（顺序→粗零偏→精调→几何一键全流程）。任务开始快照原参数，**成功才留在 RAM，失败/取消自动回滚并停机**，所有分支 `finally` 强制 `run_req=0` 并确认 `moe_on=0`，Flash 只在用户显式勾选/点击时写入。支持导出 `MOTOR_HALL_COMPENSATION` / `s_step_map` C 代码。离线自检：`python web_server.py --selftest --port 8799`（用含 numpy 的 Python312 解释器，不占 J-Link）。
