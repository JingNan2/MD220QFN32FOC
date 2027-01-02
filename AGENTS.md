# 【主目录与 24kHz 合并更新说明（2027-01-02 17:12 定版）】

- **唯一主工程目录**：`D://project//MCU//YS32//FOC学习//MD220QFN32FOC-mainV0.2//MD220QFN32FOC-main`（工作区根目录 A）。
- **底层基线已切换为 C 分支（24kHz）**：2027-01-02 下午把 `D://project//MCU//YS32//FOC学习//MD220QFN32FOC_24kHz_1231//MD220QFN32FOC-main`（C）的源码、`uvprojx`、`.sct`、`startup_ys32md220.s`（Stack_Size=0x200）合并进 A（不是之前的 16kHz B 分支！）。保留 C 的 24kHz 载波（ARR=1000）、纯 Flash 执行（无 RAMCODE1 段，代码在 Flash 运行）、头文件内联 SVM/倒数运算、缺相保护 `App1ms_ServicePhaseLoss`（`MOTOR_PHASE_LOSS_EN=1`）。
- **合并时叠加的修改**：
  1. `board_spd.c` `Spd_Disable()`：移植手/自动无扰切换修复（跟踪 `s_ref_ramp_rpm` 与实际 `iq_ref` 预置积分器，修掉切回速度环从 0rpm 爬坡猛踩刹车至 -BRAKE 甚至 Hall Lost 的 Bug，已实测 24kHz 下平顺）。
  2. `motor_param.h` 新增 `MOTOR_A_TO_IQ(a)`：安培值直接转 `iq_ref` counts（正负对称四舍五入，409.5 counts/A，1 count≈2.442mA）。
  3. 上电默认纯电流环：`MOTOR_CONTROL_MODE = MOTOR_CTRL_MODE_CURRENT`（`spd_en=0`），`MOTOR_IQ_DEFAULT_CNT = MOTOR_A_TO_IQ(0.30f)` = 123 counts（0.30A）。`run_req` 上电默认 1 自动启动。
  4. 零偏：`MOTOR_HALL_COMPENSATION` 宏改为 `17400`；且 Flash 参数槽 **新槽 `0x6F00`（seq=16）** 已通过固件 `param_save_cmd=1` 保存 `comp=17400`（flags=3），上电 `Hall_Load` 加载 `0x6F00` 得 `comp=17400`。旧槽 `0x6E00`（seq=15，comp=14621）保留作备份。烧录务必保留工程自带 `-S0` 扇区擦除。
  5. 电流环 PI 保持 C 默认：`MOTOR_CUR_BW_HZ=2400.0f`、`MOTOR_CUR_PI_SCALE=1.0f`（24kHz 折算初值 `cur_kp_q4=906, cur_ki_q8=432`），`MOTOR_DECOUPLE_EN=0`（C 量产默认裁掉解耦）。
  6. `MOTOR_SNAP_EN` 量产恢复为 `0`（与 C 原默认一致）：注意本工程纯 Flash 执行在 24kHz 下 ISR 预算 2000 cycles，若临时把 `MOTOR_SNAP_EN` 改 1 用于快照调参，连续录制期间 ISR 峰值可达 2613 cycles 使 `isr_ovf_cnt` 增长（停录即停增，不触发停机）；录制外的空跑 `isr_ovf` 为 0（最大单拍峰值约 1926~1989 cycles）。
- **实测效果（纯电流环 0.30A、零偏 17400、24kHz）**：相电流 **THD ≈ 4.8%~5.05%（H5≈4.2%）**，`iq` 纹波 std≈8mA，`id` 纹波 std≈16mA，转速平衡在约 2700~2850rpm，`fault_code=0`。
- **备份位置**：`..\backup_A_pre_sync_20270102`（A 原 12月29日旧版备份）、`..\backup_A_pre_c24khz_merge_20270102`（16kHz B 合并进 A 的版本备份）、Flash 参数槽备份 `D://project//MCU//YS32//diag_cur_0102//flash_param_slots_backup_0102.json`。

---

# AGENTS.md — HallFOC_MD220 V0.2（有感 FOC 工程）

> 本文件供 AI 编码助手（KimiCode 等）作为项目主上下文。改代码前先读这里的约束与约定。
> 基线日期：2026-12-29（V0.2，换了新电机，算法重构版）。
> **跨设备继续工作 / 最新进度交接**：先读 **`docs/WORK_PROGRESS_HANDOFF.md`**（含未烧录待办、JLinkScope 用法与移植、下一步离线扇区标定计划）和工作区记忆 `.workbuddy/memory/MEMORY.md`。

## 1. 硬件、工具链与编译

- MCU：YS32MD220 QFN32，**Cortex-M0 @ 48MHz，无硬件除法器、无 FPU**。
  Flash 28KB（0x08000000 起），SRAM 4KB。
- 编译器：Keil MDK AC5（ARMCC v5）。工程文件：`MDK-ARM/HallFOC_MD220_optimized.uvprojx`。
- 分散加载文件：工程固定使用 `MDK-ARM/HallFOC_MD220_ram.sct`（不是 Objects 自动生成的那个）。
  当前定版为纯 Flash 运行（.sct 已去掉 RW_IRAM2 / RAMCODE1 段，无函数挂 RAM_HOT），RW_IRAM1 为 0x20000000..0x20001000（24kHz 重拍优化后实占 1176B：数据+512B 栈+80B 边沿队列，Stack_Size=0x200），其余约 2.9KB SRAM 全空闲。
- CLI 编译命令（在 MDK-ARM 目录执行，Git Bash 注意 bash 的 `type` 不是查看文件命令，用 `cat`）：
  ```bash
  cd "D:/project/MCU/YS32/FOC学习/MD220QFN32FOC-mainV0.2/MD220QFN32FOC-main/MDK-ARM"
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
- PWM：当前 24kHz 重拍优化定版（`MOTOR_PWM_KHZ=24`，中心对齐 `BOARD_PWM_PERIOD=1000`，单拍预算 2000 cycles；3000rpm 纯 Flash 实测普通拍中位 ~1391 cycles、边沿重拍峰值 ~1915 cycles，`isr_ovf_cnt` 30s 增量=0，`jeoseq/systick`≈24.0，转速 std ~2.9rpm。关键改动：①`board_adc.c` 读完 JDR 后立即清 JEOSEQ 防长中断合并丢拍；②`board_spd.c` 霍尔边沿 ISR 只入队 16 项无锁环形队列（存精确 `jeoseq_count`），测速窗口/EMA/扇区宽度统计移到后台 `BoardSpd_DrainEdges`（`AppStage_Loop` 与 `BoardSpd_On1ms` 调用，入队时间戳算 dt 故结果与即时处理一致）；③`HallInterpEdgeReset` 强制内联进 `HallAngInterpRaw`，`w_old` 用局部 `w_old_prev` 在**覆盖** `s_cur_width_q16` 之前取出（严禁在 `s_cur_width_q16 = base_next - base` 之后再读它当上一扇区宽度——2026-12-30 曾因读晚一步使斜率分子分母错位一扇区，`s_advance_q16` 在 376~447 跳、电流 3 次谐波飙到 37%，修复后 adv 稳定 403~416、THD 45.5%→26.2%、`iu` 峰峰值 0.947A→0.742A，优于对照纯 SRAM 16kHz 版 THD 32.4%）；④`board_qmath.h` `BoardQ_RecipQ20Fast` 二分归一化内联（全量 0..65535 与原版逐位一致），SVM 以 `board_svm.h` 中 `BoardSvm_CalSinCosFast`/`BoardSvm_UsOutABFast` 内联进纯 Flash `BoardIl_Step`。注意：把 IL/霍尔放 RAM 的试验曾引发 iq_ref/转速振荡，故维持纯 Flash。16kHz 原配置（`MOTOR_PWM_KHZ=16`、`BOARD_PWM_PERIOD=1500`、预算 3000）与基线备份见 `backup_pre_pwm24k_20261230/`，24kHz 优化定版源码备份在其子目录 `final24k_edge_opt/`）；FG 滑行积分比例已改为 `FG_COAST_NUM/FG_COAST_DEN = 2048/(1875*BOARD_PWM_FREQ_KHZ)` 随载波频率自动同步（16kHz 等价原 1024/15000，24kHz 不再硬编码 /15000）；死区 0.45us ≈ 21~22 计数。
- ADC：3 路注入，采样顺序 `JDR3=Udc(ADC_Channel_2)`、`JDR4=Iu(OPA1)`、`JDR5=Iv(OPA2)`；只采两相，`iw = -(iu+iv)`。
  零偏在 `BoardAdc_CaptureOffset()`（256 次采样）获取。
- Hall 输入：HU=PF1，HV=PF0，HW=PB9（内部上拉，状态编码 `u|(v<<1)|(w<<2)`）。
- UART / FG：正常 FOC 不使用串口（调试用 jlinkscope/SWD）。**PB3（QFN32 第 26 脚，UART1_TX AF2，板上网络名 `FG_mcu`，经 R26=1kΩ 直连 XH-4PWB J1 第 4 脚 `FG`）默认用作 FG 转速脉冲输出**（`board_fg.c/h`，参数 `MOTOR_FG_EN/PPR/MIN_RPM/OPEN_DRAIN` 在 `motor_param.h`）。默认 `MOTOR_FG_POS_LOCK_EN=1` 为**转子电角度锁相**：在 ADC 中断（16kHz，`BoardFg_OnPwmAngle(s_angle_q16)`）按 FOC 电角度增量×PPR/极对数推进 FG 相位，`MOTOR_FG_PHASE_DEG10` 设定上升沿电角度（默认 0°），滑行(MOE=0)时退化为按实测 `speed_fb_rpm` 积分，每机械转严格 PPR 脉冲，TIM3 不占用；设 `MOTOR_FG_POS_LOCK_EN=0` 退回原 TIM3 定时器方案（ARR 预装载按 `speed_fb_rpm` 翻转）。两种模式停转/低于 `MOTOR_FG_MIN_RPM` 均保持高电平。使能 FG 时禁止同时调用 `BoardUart_Init`（引脚冲突）；`MOTOR_FG_EN=0` 时 PB3 恢复为上拉输入。`board_uart.c/h` 仍仅保留调试接口、无调用方。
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
  - 缺相保护（`App1ms_ServicePhaseLoss()`，1ms 主循环纯整数无除法）：近零带判据为 `|ix|*K < Iref`（Iref 为 `id_ref/iq_ref` 矢量幅值 `max+3/8*min` 近似，且须 `Iref >= MIN_CURR_A`(默认 0.12A，约 49 counts；实测 0.40A 会高于空载 iq_ref 导致豁免屏蔽)）。锁定候选相后**只盯该相自己的电流**是否持续处于近零带，连续满足 `MOTOR_PHASE_LOSS_MS`(默认 100ms) 报 `FAULT_PHASE_LOSS=9`、`stop_reason=9` 并 `S3_StopSafe()` 锁存停机（不自动重试）。正常过零时该相电流很快恢复幅值即清零，故不同相的过零点不会串联。`MOTOR_PHASE_LOSS_CURR_K`（默认 4）**越小越灵敏**（K=3/100ms 在 2 对极约 36rpm 以上不误报，K=4 约 27rpm 以上）。豁免 CAL/LEARN/IDLE、I-f 对齐段、锁相保持段、零速停机收尾段。观测 `phase_loss_phase`（0=U,1=V,2=W,3=多相,0xFF=无）与 `phase_loss_ms`。
  - 实机验证（2026-12-30，3000rpm 空载拔 V 相，`MIN_CURR_A=0.12f`）：拔线后 0ms 豁免空等立即锁相（iq_ref=120 counts≈0.29A > 0.12A），**约 102ms**（95~110ms）触发 `fault_code=9`/`stop_reason=9`/`fault_flags=0x200`、`phase_loss_phase=1` 并锁存停机（旧 0.40A 门槛实测约 831ms）；启动 I-f 对齐/加速段 `phase_loss_ms` 瞬时峰值仅 23ms 即清零，3000rpm 稳态拔线前峰值 ≤7ms，无误触发。
  - Udc（2026-12-30 起完成回差恢复闭环，实现在 `App1ms_ServiceUdc()`）：**OVP 28V 触发 / 27V 恢复**（27~28V 回差区保持闭锁，须降到 27V 以下连续稳定 `MOTOR_UDC_RECOVER_MS`=200ms 才清 OVP），触发持续 5ms，运行/停机态均监测；**LVP 10V 触发 / 11V 恢复**（10~11V 回差区保持闭锁）：运行中跌破 10V 持续 5ms 报 `FAULT_LVP` 停机锁存，停机/上电态跌破 10V 只置 `udc_start_lock=1`（欠压启动闭锁，不报故障码）；闭锁期间母线须升到 11V 以上稳定 200ms 才解锁（LVP 故障恢复与解锁同拍释放）。闭锁未解除时 `run_req=1` 无法强启（纯欠压启动闭锁期发的 `run_req=1` 会挂起、解锁后自动启动；已报故障码期间发的 `run_req=1` 会被清回 0，需恢复后重新发）。恢复只清对应的 `fault_code`/`stop_reason`，不误清其它故障；`fault_flags` 历史位图保留。`AppStage_Start()` 不再越权清 `udc_fault`。`MOTOR_UDC_AUTO_RESTART=1` 时恢复后自动恢复 `run_req=1`（仅 `spd_ref>0`、非 CAL、`udc_start_lock=0`）。上电默认 `udc_start_lock=1`，母线升至 11V 稳定 200ms 后解锁（上电自启动约顺延 200ms）。
- 故障码 `fault_code` / `stop_reason`：
  - `FaultCode_t`：0 无，1 OCP_HW，2 OCP_SW，3 HALL_LOST，4 ISR_OVF，5 RETRY_LIMIT，6 OVP，7 LVP，8 STALL，9 PHASE_LOSS（缺相，`fault_flags` 对应位 0x200）。`fault_flags` 为历史位图，恢复不清。
  - `stop_reason`：1 软 OC，2 OCP 重试超限，3 OVP，4 LVP，5 堵转，6 OCP 锁定，7 零速停机，8 校准模式停止，9 缺相保护。

## 8. 电流环解耦前馈

编译宏 `MOTOR_DECOUPLE_EN = 0`（`motor_param.h` 3b 节，Plan A 起默认裁掉省 60B SRAM；改回 1 才编入解耦代码，`decouple_user_en` 变量仍保留供 Web 读写）；电感统一引用 3 节唯一的 `MOTOR_PHASE_L_MH`（原 `MOTOR_LD_MH`/`MOTOR_LQ_MH` 已删除，表贴电机 Ld≈Lq 不重复维护）。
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
- **Web 工作台升级（2026-12-30）**：新增 `web_static/workbench.css` / `workbench.js`，左侧分「通道 / 调参 / 采集 / 工程」。子图标题左侧「⠿ 拖出」可把单图移到独立窗口（Ctrl 拖动=复制），后端 `clone_view` 同时克隆实时配置或快照/回放数据；调参台支持搜索、收藏、步进、批量写、任意 AXF 变量与 JSON 导入导出。工程页通过 `KeilBuildManager` 调 UV4 CLI，支持 `build_status/build_config/build_start/build_cancel`，动作 `build/rebuild/flash/build_flash/rebuild_flash`；烧录前自动 `run_req=0`、等 MOE=0 且 |rpm|≤20、释放 J-Link，烧录后重载符号并重连，只有用户勾选才恢复原运行状态。已实测 Web 编译与完整烧录链路通过（0 Error/0 Warning、Verify OK、恢复 3000rpm）。备份后缀 `.bak_workbench`，详细用法见 `PC_Tools/jlink_scope/README.md`。

- **16kHz 快照编译开关 MOTOR_SNAP_EN（motor_param.h 第8节，默认 0）**：MOTOR_SNAP_EN=0 时 board_adc.c/.h 中 g_snap_data（1024B）及全部快照控制变量、Snap_ReadSrc/Snap_IsrTick 和 ADC ISR 内调用均不参与编译。实测 =0：Code=20324、RW+ZI=1240B（较开启省 1056B SRAM、Flash Code 少 624B），RW_IRAM1 余量由 8B 增至 1064B；=1：Code=20948、RW+ZI=2296B，快照完整恢复。两种状态均 0E0W。网页端无需改 JS：web_server.py 按 axf 中是否有 g_snap_data/g_snap_cmd 自动设置 snap_supported（关闭时快照面板自动禁用，普通 J-Link 轮询曲线不受影响），cmd_snap_capture 缺符号时报错提示开启宏。改动宏烧录后务必在网页点「载入符号」刷新变量地址（快照变量删除后其后 RAM 符号地址前移）。

- **16kHz ISR 周期优化（2026-12-30）**：针对实测典型 isr_cyc_last≈1635（偶发霍尔边沿拍 2656）优化。①board_il.c：Clarke/Park/反Park/PI/矢量限幅/抗饱和回灌用 static __forceinline 内联进 RAM_HOT 的 BoardIl_Step，积分器先读局部寄存器算完一次写回 s_int_id_q8/s_int_iq_q8；先记录 ud_requested 再单轴钳位（保持原回灌差额）；diff==0 时跳过回灌（原逻辑加0且积分已限幅，等价）；解耦在 decouple_en==0 且 s_ff_ud==0 且 s_ff_uq==0（Il_FilterFf 目标0精确收敛）时整体跳过 Flash 的 Il_DecoupleStep，Il_DecoupleStep 改为只写 s_ff_ud/s_ff_uq 不接收 ud/uq 指针（避免局部变量取地址压栈）。②board_svm.c：Svm_InverseClarke/ZeroSequence/PhaseToCcr 全部 static __forceinline（注意 AC5 在 oTime=0 下普通 static __inline 对多分支函数不内联，会落到 Flash 产生跨区 veneer），先算好三路 CCR 再按原顺序调 BoardPwm_EnableAll→BoardPwm_SetCompareUVW。③board_adc.c：Adc_ReadInjected/Adc_UpdateCurrents/Adc_TrackBudget __forceinline，TIM14 直接读寄存器。④霍尔快/冷路径拆分：board_hall.c 的 BoardHall_Poll 改 RAM_HOT；app_stage.c 的 AppPwm_UpdateHallSample 改 RAM_HOT 仅保留快路径（20条指令），霍尔跳变后的测速/CAL/LEARN 拆到 Flash 的 RAM_FN AppPwm_OnHallStateEdge（逻辑逐行未动），避免在 RAM 里生成 144B 跨区跳板。未改 .sct、未改 oTime、未动保护/限幅阈值。验证：UV4 0E0W，Code=20280、RW_IRAM1=0x4D8(1240B) 不变、RW_IRAM2=0x69C(1692B/1792B，余100B，MOTOR_SNAP_EN=1 也可链接)；Python 20 万组边界差分仿真新旧公式逐位一致。备份 backup_pre_isr_opt_20261230/。烧录后实测 isr_cyc_last/isr_cyc_max 验证收益。
- **RAM Plan A「性价比王」优化（2026-12-30 晚，已编译 0E0W）**：目标“少量 ISR 时间换大量 SRAM”，保留功能不裁自学习/CAL。①`RAM_HOT` 从以下函数移除（回 Flash 执行）：`app_stage.c` 的 `HallAngInterpRaw`、`AppPwm_UpdateHallSample`、`AppPwm_UpdateElectricalAngle`、`AppStage_OnPwmTick`，`board_hall.c` 的 `BoardHall_Poll`；`RAM_HOT` 仅剩 `BoardAdc_IRQHandler`(134B)、`BoardIl_Step`(384B)、`BoardSvm_CalSinCos`(72B)、`BoardSvm_UsOutAB`(200B) 四个核心函数（函数体合计 790B）。②`MOTOR_DECOUPLE_EN` 由 1 改 0（彻底裁掉解耦，省 60B SRAM + Flash；Web `decouple_user_en` 变量保留，需勾选生效须先把宏改回 1）。③`BoardPwm_SetCompareUVW/EnableAll`（移入 `board_pwm.h`）与 `BoardIsrTim_Cnt/Delta`（移入 `board_isrtim.h`）改为 `static __forceinline`，从 `.c` 删除实体，RAM 与 Flash 调用点均直接展开无 veneer。④启动文件 `startup_ys32md220.s` 的 `Stack_Size` 由 0x280(640B) 降为 0x200(512B)：`--info=stack` 实测 main 最大链 224B（自学习写 Flash 链）、ADC ISR 链 144B(+32B 硬件帧)，加优先级 0 刹车中断嵌套最坏约 456B < 512B（余约 56B）。⑤实测链接尺寸（MOTOR_SNAP_EN=0）：Code=19792 RO=1492 RW=388 ZI=716，ROM=21356B(20.86KB)；RW_IRAM1=0x450(1104B/2304B，余1200B)，RW_IRAM2=0x374(884B/1792B，余908B)，总 SRAM 占用 1988B(48.5%，原 2932B/71.6%，省 944B)，物理空闲 2108B。附带收益：MOTOR_SNAP_EN=1 现在也能 0E0W 链接（IRAM1=0x870 余 144B）。备份 `backup_pre_ram_planA_20261230/`。烧录后需网页点「载入符号」，并实测 `isr_cyc_last`（预估普通拍 1150~1300 cycles）与 `isr_cyc_max`（预算 3000）。

- **结构体对齐重排（2026-12-30 22:15）**：`board_ctx.h` 的 `BoardCtx_t`（`g_board`）按 4B→2B→1B 对齐重排字段（含 iu/iv/iw 共 12 个 2B 字段），尺寸由 60B（内部空洞 9B）降为 52B（仅末尾 3B 对齐补齐），字段名/类型/volatile 均未改，初始化用 `memset(&g_board,0,sizeof)` 不受影响。编译 0E0W，RW_IRAM1=0x448(1096B)，总 SRAM 1980B(48.34%)，ROM 仍 21356B。注意：`g_board` 成员偏移已变，烧录后网页必须点「载入符号」。另外清理了 `board_hall.c` 顶部用户临时粘贴的 `struct a` 位域草稿（语法错误且未使用，原样备份在 `backup_pre_struct_reorder_20261230/User/src/board_hall.c`）。备份目录 `backup_pre_struct_reorder_20261230/`。

- **RAMCODE1 逐项搬回 Flash 实验①（2026-12-30 22:24，已烧录实测）**：用户授权 AI 直接编译并用 `UV4.exe -f "<uvprojx>" -t HallFOC_MD220 -o flash.log` 烧录（Erase Sectors，自动 Verify OK 并运行；烧前须网页 J-Link 停机并 `disconnect` 释放 J-Link，烧后 `connect`+`load_symbols` 重载符号）。注意：勿用 `JLink.exe -device Cortex-M0 loadfile`（无 YS32 Flash Loader，报 Writing target memory failed）。实验①将 `board_adc.c` 的 `BoardAdc_IRQHandler` 去掉 `RAM_HOT`（仅改这一处），全量编译 0E0W：RW_IRAM1=1096B、RW_IRAM2=704B(0x2C0)，总 SRAM 由 1980B 降至 **1800B（省 180B，占 4KB 的 43.95%）**，ROM 由 21356B 降至 **21320B（-36B）**。3000rpm 实机实测：普通拍中位数由 **1239 → 1262 cycles**（仅 +23 cycles，1256~1264 集中分布），清零 `isr_cyc_max` 观察 6s 峰值由 **2247 → 2270 cycles**（+23 cycles，占 3000 预算 75.7%），`isr_ovf=0`、`isr_ovf_cnt=0`、`fault_code=0`。备份 `backup_pre_isr_to_flash_20261230/`。剩余 RAM 热代码：BoardIl_Step（IRAM2 约 408B）与 SVM CalSinCos+UsOutAB（约 296B）。

- **RAMCODE1 全部组合实机烧录对比并定版 C3 全 Flash（2026-12-30 22:30，最终定版已烧录验证）**：AI 自动完成 4 组合+前 2 档共 6 组真编译、真烧录（`UV4 -f`）、3000rpm 实测（普通拍取约 230~241 次采样中位数，峰值清零 `isr_cyc_max` 后测 5~6s）：
  ①P0 Plan A 基线（RAM 留 ADC_ISR+Il_Step+SVM）：IRAM2=884B，总 SRAM=1980B(48.34%)，ROM=21356B，普通拍中位 1239，峰值 2247(74.9%)。
  ②S0 ADC ISR 壳层回 Flash：IRAM2=704B，总 SRAM=1800B(43.95%)，ROM=21320B，中位 1262(+23)，峰值 2270(+23)。
  ③C1 再移 UsOutAB 回 Flash（RAM 剩 Il_Step+CalSinCos）：IRAM2=500B，总 SRAM=1596B(38.96%)，ROM=21336B，中位 1357，峰值 2367(78.9%)。
  ④C2 SVM 全回 Flash（RAM 只剩 Il_Step）：IRAM2=432B，总 SRAM=1528B(37.30%)，ROM=21348B，中位 1390，峰值 2397(79.9%)。
  ⑤C4 仅 Il_Step 回 Flash（RAM 只剩 SVM）：IRAM2=296B，总 SRAM=1392B(33.98%)，ROM=21332B，中位 1434，峰值 2442(81.4%)。
  ⑥C3 全 Flash（IRAM2=0B，RAM 热代码清零）：总 SRAM=**1096B(26.76%)**，ROM=**21292B(最小)**，普通拍中位 **1488**（终验定版实测 1485，min 1479，p95 1501），清零后峰值 **2497 cycles(83.2%，余 503 cycles)**，`isr_ovf=0`、`isr_ovf_cnt=0`、`fault_code=0`、转速波动 ±0.3rpm。边际收益分析：C4→C3 再省 296B 仅多花 ~54 cycles（每省 1B 仅花 0.18 cycles），而 C4 相对 C3 留 296B 只换回 54 cycles，故 C3 性价比最高、最接近官方内存模型。定版处理：`HallFOC_MD220_ram.sct` 去掉 `RW_IRAM2` 段（`RW_IRAM1` 上限设为 0x1000），消除空段 L6314W 警告，全量重建 **0E0W**；源码中原 4 个 `RAM_HOT` 均已移除（`RAM_HOT` 宏与 `.sct` 注释内恢复方法保留，便于日后 A/B）。所有配置自学习/测速/保护功能与阈值均未改动。定版备份 `backup_pre_isr_allflash_20261230/`（恢复混合模式可从这里或 `backup_pre_ram_planA_20261230/` 找回）。原始数据存工作区 `isr_ram_move_sweep.json` 与 `isr_ram_tradeoff_final.csv`。
