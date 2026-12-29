# FOC 控制流程图与代码对应说明

> 适用工程：YS32F031 / MD220，霍尔有感 FOC（APP_STAGE=5）
> 目标：把“标准 FOC 框图”的每个模块对应到本工程的函数、变量和执行位置。
> 说明基于当前代码（2026-12-10），行号会随修改变化，优先按函数名查找。

---

## 1. 先理解三条时间线

本工程不是所有事情都在中断里做，而是分成三层：

| 时间层 | 频率 | 入口 | 主要工作 |
|---|---|---|---|
| ADC 中断（电流环） | 16 kHz（62.5 µs） | `ADC_COMP_IRQHandler` → `BoardAdc_IRQHandler` | 读相电流、Hall 采样、角度更新、Clarke/Park、Id/Iq PI、反 Park、SVPWM、写 CCR |
| 1 ms 任务 | 1 kHz | `SysTick_Handler` 置 `ms_flag` → 主循环 `AppStage_On1ms()` | 速度测量、速度环（内部 2 ms 分频）、Hall 超前角、Udc 保护、堵转、OCP 状态机、电流给定更新 |
| 主循环 | 空闲 | `AppStage_Loop()` | `run_req` 启停边沿、UART 轮询 |

关键点：

- **电流环在 ISR，速度环在 1 ms 任务**，两者天然分开。
- 速度环虽然是 1 ms 调用，但 `BOARD_SPD_PERIOD_MS = 2`，实际每 2 ms 计算一次。
- 默认 `MOTOR_CONTROL_MODE = MOTOR_CTRL_MODE_CURRENT`，上电 `spd_en = 0`，只跑电流环；要跑速度环需运行时把 `spd_en` 置 1。

---

## 2. 标准 FOC 框图 → 代码总表

| 图中模块 | 代码位置 | 关键函数 / 变量 | 说明 |
|---|---|---|---|
| 目标速度 | `User/src/app_stage.c` | `spd_ref` | 机械 rpm，默认 `MOTOR_SPD_REF_RPM = 3000` |
| 反馈速度 | `User/src/board_spd.c` | `g_spd.speed_fb_rpm` | Hall 边沿周期测速，带符号 |
| 速度误差 + PI | `User/src/board_spd.c` | `BoardSpd_Run` → `Spd_ComputeTargetIq` → `BoardPi_Run` | 2 ms 一次，Q15 PI，带目标斜坡/前馈/限幅 |
| Iqref | `User/src/app_stage.c` | `g_spd.iq_cmd_cnt` → `IqCmd()` → `g_il.iq_ref` | 还包含锁相保持、Id→Iq 交接、手动电流模式 |
| Idref = 0 | `User/src/app_stage.c` | `IdCmd()` | 闭环稳态返回 0；I-f 阶段返回对齐/强拖 Id |
| 电流误差 + PI | `User/src/board_il.c` | `BoardIl_Step` 里的 `s_pi_id`、`s_pi_iq` | 16 kHz；PI 实现在 `board_pi.c` |
| Uq / Ud | `User/src/board_il.c` | `g_il.uq_q15` / `g_il.ud_q15` | Q15 电压，`32768 ≈ Udc/√3` |
| 电压限幅 | `User/src/board_il.c` | `Il_LimitVoltage` | 每轴限到 `BOARD_IL_PCT_MAX/2`（约 80%） |
| 矢量合成 / 反 Park | `User/src/board_il.c` | `Il_InversePark` | Ud/Uq → Uα/Uβ |
| SVPWM | `User/src/board_svm.c` | `BoardSvm_UsOutAB` → `Svm_InverseClarke` / `Svm_ZeroSequence` / `Svm_PhaseToCcr` | 零序注入，直接算三相 CCR |
| 三相逆变桥 | `User/src/board_pwm.c` | `BoardPwm_SetCompareUVW` | TIM1 CH1/2/3 互补 PWM |
| PMSM | 硬件 | — | — |
| 相电流采样 | `User/src/board_adc.c` | `Adc_ReadInjected`、`Adc_UpdateCurrents` | 只采 Iu、Iv（OPA1/OPA2），`Iw = -(iu+iv)` |
| Clarke 变换 | `User/src/board_il.c` | `Il_ClarkePark` | 直接由 iu、iv 算 iα、iβ，不显式算 iw |
| Park 变换 | `User/src/board_il.c` | `Il_ClarkePark` | 用 `BoardSvm_CalSinCos(角度)` 的 sin/cos |
| 转子位置解算 | `User/src/board_hall.c` + `app_stage.c` | `BoardHall_Poll`、`S3_HallToStep`、`HallAngInterp` | Hall 状态 → 扇区 → 60° 内插值 |
| 角度偏移/超前 | `User/src/app_stage.c` | `eang_ofs`、`hall_lead`、`s_phase_adv_q16` | 零点校准 + 随速度的超前角 |
| 转速计算 | `User/src/board_spd.c` | `BoardSpd_OnHallEdge`、`BoardSpd_On1ms`、`Spd_UpdateRpm` | 边沿周期，多边沿窗口 + EMA |
| θ 送入 Park / 反 Park | `User/src/app_stage.c` | `s_angle_q16` → `BoardIl_Step` | 同一个角度同时用于两个变换 |
| 保护（图中没有） | `User/src/board_comp.c`、`app_stage.c` | `BoardComp_OnTim1Break`、`App1ms_ServiceUdc`、`App1ms_ServiceStall`、`App1ms_ServiceFault` | 硬件 OCP、Udc、堵转、OCP 重试 |
| 启动（图中没有） | `User/src/app_stage.c` | `AppStage_Start`、`Ol_*`、`S5_ServiceIfRun`、`S5_LockSnap` | I-f 强拖 → Hall 锁相 → 闭环 |

---

## 3. 一次 16 kHz 中断的完整调用链

```
TIM1 OC4 触发 ADC 注入组
        ↓
ADC_COMP_IRQHandler()                  User/src/ys32md220_it.c
        ↓
BoardAdc_IRQHandler()                  User/src/board_adc.c
        ├─ Adc_ReadInjected()          JDR3=Udc, JDR4=Iu, JDR5=Iv
        ├─ Adc_UpdateCurrents()        offset 去偏置，iw = -(iu+iv)
        ├─ AppStage_OnPwmTick()        User/src/app_stage.c
        │   ├─ 停机/OCP 早退检查
        │   ├─ AppPwm_UpdateHallSample()      BoardHall_Poll + BoardSpd_OnHallEdge
        │   ├─ AppPwm_UpdateElectricalAngle() I-f 角度累加 / Hall 插值 + 偏移 + 超前
        │   └─ BoardIl_Step()                 Clarke/Park → 两路 PI → 限幅 → 反 Park → SVM
        ├─ 清 ADC 标志
        └─ Adc_TrackBudget()           记录 cycm、检测 isr_ovf
```

`AppStage_OnPwmTick` 的早退条件（任一满足就跳过控制）：

```c
run_req == 0 || g_board.moe_on == 0 ||
g_board.ocp_latched != 0 || soft_oc != 0
```

所以故障停机时 ISR 几乎不占时间。

---

## 4. 1 ms 任务与 2 ms 速度环

`AppStage_On1ms()` 的调用顺序（`User/src/app_stage.c`）：

1. `App1ms_ServiceUdc()`：母线过压/欠压，5 ms 确认，200 ms 恢复
2. `App1ms_ServiceSoftOc()`：软件过流（当前 `MOTOR_SOFT_OC_ENABLE=0`，被编译掉）
3. `App1ms_UpdateClocks()`：ISR 周期/占用统计
4. `App1ms_UpdateHall()`：Hall 有效性、错误计数
5. `BoardSpd_On1ms()`：更新转速 `g_spd.speed_fb_rpm`
6. `App1ms_UpdateAdvance()` / `App1ms_UpdatePhaseAdvance()`：Hall 超前角及低通
7. `App1ms_RampClOffset()`：OL→Hall 角度偏移缓降
8. IF_RUN 计时
9. `App1ms_UpdateHandoff()`：Id→Iq 交接斜坡
10. `App1ms_ServiceStall()`：堵转/掉速计数
11. `App1ms_ServiceState()`：正常时跑速度环；故障时进 `App1ms_ServiceFault()`
12. `App1ms_UpdateCurrentRefs()`：`IdCmd()` / `IqCmd()` → `g_il.id_ref` / `g_il.iq_ref`

速度环内部：

```
BoardSpd_Run(1) 每 1 ms 被调用
  └─ s_speed_tick_ms >= BOARD_SPD_PERIOD_MS(2) 才执行
       ├─ Spd_RampRef()          目标转速斜坡
       ├─ BoardPi_Run(&s_speed_pi)  速度 PI
       ├─ Spd_AddFeedForward()   Iq 前馈
       ├─ Spd_SlewIq()           Iq 变化率限制
       └─ Spd_ClampOutput()      Iq 上下限
            → g_spd.iq_cmd_cnt
```

注意：速度 PI 的输出是 **Iq 电流指令（ADC counts）**，不是电压。

---

## 5. 启动状态机（标准图里没有）

状态定义在 `app_stage.c`：

| 状态 | 值 | 含义 |
|---|---|---|
| `APP_STATE_IDLE` | 0 | 停机 |
| `APP_STATE_IF_RUN` | 1 | I-f 强拖启动 |
| `APP_STATE_HALL_LOCK` | 2 | Hall 闭环 FOC |

流程：

```
run_req 0→1（主循环检测）
   ↓ 清 OCP latch、检查 udc_fault/soft_oc
AppStage_Start()
   ↓ state = IF_RUN，角度 = Hall D 轴 + eang_ofs，开 MOE
IF_RUN
   ├─ 前 MOTOR_ALIGN_MS(200ms)：Id 从 0 斜坡到 ALIGN_ID(220)
   ├─ 之后：角度按 Ol_Dth() 旋转，Id = PULL_IQ(220)，Iq = 0（A 模式）
   └─ S5_ServiceIfRun()
        Hall 有效 && 转速 >= HANDOFF_RPM(70) 持续 LOCK_MS(50ms)
        ↓
      S5_LockSnap()
        ↓ state = HALL_LOCK，预置速度/Iq，保持电流
HALL_LOCK
   ├─ 前 LOCK_HOLD_MS(200ms)：固定 Iq 保持
   ├─ 前 HANDOFF_RAMP_MS(150ms)：Id→Iq 交接
   └─ 之后：Id*=0，Iq* 来自速度环或手动
```

异常路径：

- Hall 超时/非法：`S5_UnlockToOl()` 回到 IF_RUN（`FAULT_HALL_LOST`）
- 堵转：`App1ms_ServiceStall()`，第 1/2 次回 I-f，第 3 次停机
- 硬件 OCP：Break 中断立即封 MOE，1 ms 状态机按 `MOTOR_OCP_RECOVER_EN` 决定重试或停机

---

## 6. 关键变量与单位

| 变量 | 含义 | 单位/范围 | 位置 |
|---|---|---|---|
| `g_il.id` / `g_il.iq` | 实测 d/q 电流 | ADC counts（本板约 409.6 counts/A，±2048 ↔ ±5A） | `board_il.h` |
| `g_il.id_ref` / `g_il.iq_ref` | d/q 电流给定 | ADC counts | `board_il.h` |
| `g_il.ud_q15` / `g_il.uq_q15` | d/q 电压指令 | Q15，32768 ↔ Udc/√3 | `board_il.h` |
| `g_spd.speed_ref_rpm` | 速度给定（带方向） | 机械 rpm | `board_spd.h` |
| `g_spd.speed_fb_rpm` | 速度反馈 | 机械 rpm，带符号 | `board_spd.h` |
| `g_spd.iq_cmd_cnt` | 速度环输出 Iq 指令 | ADC counts | `board_spd.h` |
| `s_angle_q16` | 电角度 | Q16，65536 = 360° 电角度 | `app_stage.c`（static，需在 Watch 里加） |
| `s_state` | 当前状态 | 0/1/2 | `app_stage.c`（可用 `AppStage_GetState()`） |
| `run_req` | 启停请求 | 0/1 | `app_stage.c` |
| `spd_en` | 速度环使能（运行期） | 0/1 | `app_stage.c` |
| `dir_inv` | 反转 | 0/1 | `app_stage.c` |
| `eang_ofs` | Hall 零点细偏移 | Q16 角度计数 | `app_stage.c` |
| `hall_adv_deg10` | 相位超前角 | 0.1° | `app_stage.c` |
| `fault_code` | 最新故障码 | `FaultCode_t` | `app_stage.h` |
| `fault_flags` | 故障历史位图 | bit0..8 | `app_stage.h` |
| `stop_reason` | 停机原因 | 1 软过流 / 2 OCP 重试超限 / 3 OVP / 4 LVP / 5 堵转 / 6 OCP 锁定 | `app_stage.c` |
| `g_board.iu/iv/iw` | 相电流 | ADC counts（去偏置后） | `board_ctx.h` |
| `g_board.udc_raw` | 母线 ADC | 12 位，4095 ↔ 30 V（R1=10k/R2=2k，Vref=5V） | `board_ctx.h` |
| `g_board.moe_on` | 桥臂输出使能影子 | 0/1 | `board_ctx.h` |
| `g_board.ocp_latched` | 硬件 OCP 锁存 | 0/1 | `board_ctx.h` |
| `g_board.isr_cyc_max` | ISR 最大周期数 | 1 count = 1 CPU cycle | `board_ctx.h` |

故障码（`FaultCode_t`）：

| 值 | 名称 | 含义 |
|---|---|---|
| 0 | `FAULT_NONE` | 无 |
| 1 | `FAULT_OCP_HW` | 硬件 COMP→TIM1 Break |
| 2 | `FAULT_OCP_SW` | 软件过流（当前关闭） |
| 3 | `FAULT_HALL_LOST` | Hall 超时/非法 |
| 4 | `FAULT_ISR_OVF` | ISR 超出 PWM 预算 |
| 5 | `FAULT_RETRY_LIMIT` | OCP 自动重试次数用尽 |
| 6 | `FAULT_OVP` | 母线过压 |
| 7 | `FAULT_LVP` | 母线欠压 |
| 8 | `FAULT_STALL` | 堵转 |

> 注：`app_stage.h` 里 6/7/8 的注释写着 “reserved”，但代码已经实现，以本表为准。

---

## 7. 参数文件如何映射

`User/inc/motor_param.h` 是唯一的参数入口（工程单位），`User/inc/board_cfg.h` 只做 Q 格式和内部宏映射。

| motor_param.h | board_cfg.h / 代码 | 作用 |
|---|---|---|
| `MOTOR_PWM_KHZ` | `BOARD_PWM_FREQ_KHZ` | 载波频率（当前 16 kHz） |
| `MOTOR_POLE_PAIRS` | `BOARD_POLE_PAIRS` | 极对数（当前 2） |
| `MOTOR_CURRENT_SIGN` | `BOARD_CUR_SIGN` | 相电流采样极性 |
| `MOTOR_CUR_KP_PU/KI_PU` | `BOARD_PI_ID_KP/KI`、`BOARD_PI_IQ_KP/KI` | 电流环 Q15 增益 |
| `MOTOR_MOD_MAX_PU` | `BOARD_IL_PCT_MAX` | 电压限幅（0.8） |
| `MOTOR_SPD_KP_PU/KI_PU` | `BOARD_PI_SPD_KP/KI` | 速度环 Q15 增益 |
| `MOTOR_SPD_REF_RPM` | `BOARD_SPD_REF_DEFAULT` | 默认目标转速 |
| `MOTOR_SPD_PERIOD_MS` | `BOARD_SPD_PERIOD_MS` | 速度环周期（2 ms） |
| `MOTOR_HALL_LEAD` | `hall_lead` | Hall 扇区粗偏移 |
| `MOTOR_HALL_OFS_Q16` | `eang_ofs` | Hall 零点细偏移 |
| `MOTOR_HALL_ADV_DEG` | `BOARD_HALL_ADV_DEG10_DEFAULT` | 最大超前角（7.9° → 79） |
| `MOTOR_ALIGN_MS/ID_CNT` | `BOARD_S4_OL_ALIGN_MS/ID` | I-f 对齐 |
| `MOTOR_PULL_RPM/IQ_CNT` | `BOARD_S4_OL_PULL_RPM/IQ` | I-f 强拖 |
| `MOTOR_HANDOFF_RPM` | `BOARD_S5_OL_HANDOFF_RPM` | 允许切闭环的最低转速 |
| `MOTOR_SHORT_VREF_N8` | `BOARD_COMP_OCP_VREF_N8` → `BOARD_COMP_OCP_INM` | 硬件 OCP 阈值 n/8 Vref |
| `MOTOR_SHORT_FILT` | `BOARD_COMP_OCP_FILT` | COMP 数字滤波 |
| `MOTOR_OCP_RECOVER_EN` | `App1ms_ServiceFault()` 的 `#if` | 1=自动重试，0=停机等人工重启 |
| `MOTOR_UDC_*` | `BOARD_UDC_*_CNT` | 母线过压/欠压阈值 |
| `MOTOR_STALL_*` | `App1ms_ServiceStall()` | 堵转判定 |
| `MOTOR_SOFT_OC_*` | `BOARD_S1_SOFT_OC_*` | 软件过流后备（当前关闭） |

---

## 8. 你的程序与标准 FOC 图的差异

对照你给的图，需要记住这些不同点：

1. **只采两相电流**：图中 Ia/Ib/Ic 三路；本工程 Iu、Iv 两路，Iw 由 `-(iu+iv)` 重构。
2. **有 I-f 启动**：图是直接闭环；本工程必须先对齐、Id 强拖、Hall 锁相，再进闭环。
3. **默认只跑电流环**：`MOTOR_CONTROL_MODE = CURRENT`，`spd_en = 0`；图中的速度环要手动使能。
4. **Idref 闭环为 0**：无弱磁（`BOARD_FW_ID_MAX = 0`）；I-f 阶段 Idref 不为 0。
5. **没有 d/q 解耦前馈**：`board_il.c` 里没有 `ωe·Lq·iq`、`ωe·(Ld·id+ψ)` 补偿，耦合由 PI 积分吸收。
6. **Hall 角度被加工**：插值、`hall_lead`、`eang_ofs`、速度相关超前角，图里只画“转子位置解算”。
7. **测速来自 Hall 边沿周期**，不是对位置角直接微分（数学上等价，实现不同）。
8. **图和代码都没有画保护**：硬件 OCP、Udc、堵转、OCP 重试都在 1 ms/硬件层。
9. **SVM 有 120° 零角度偏移**：`MOTOR_SVM_OFS_DEG`，让 FOC 与六步 Hall 对齐。

---

## 9. 调试入口（Watch / CSV）

### 最常用的 Watch 变量

```
run_req, spd_en, spd_ref, dir_inv, foc_lock
g_il.id, g_il.iq, g_il.id_ref, g_il.iq_ref
g_il.ud_q15, g_il.uq_q15
g_spd.speed_ref_rpm, g_spd.speed_fb_rpm, g_spd.iq_cmd_cnt
g_board.hall_state, g_board.hall_valid, g_board.moe_on
g_board.ocp_latched, g_board.udc_raw, g_board.isr_cyc_max
fault_code, fault_flags, stop_reason, udc_fault
AppStage_GetState()   // 0=IDLE, 1=IF_RUN, 2=HALL_LOCK
```

### 开速度环

1. Watch 里把 `spd_ref` 设为 3000（rpm）。
2. 把 `spd_en` 置 1。
3. 若需要反向，先置 `dir_inv = 1` 再启动。

### 看波形

- `BOARD_UART_ENABLE` 和 `BOARD_UART_PRINT_ENABLE` 当前都为 0。
- 打开后 CSV 列见 `User/src/board_uart.c`，包含 `iqref/iqfb/id/ud/uq/sref/ovf/cycm/hall/edge/st/sen/moe/ocp/flt/ffl` 等。

---

## 10. 常见现象 → 先看哪里

| 现象 | 优先检查 |
|---|---|
| `run_req=1` 但电机不转 | `g_board.moe_on`、`ocp_latched`、`udc_fault`、`fault_code`、`stop_reason` |
| 一直停在 IF_RUN 进不了闭环 | `g_board.hall_valid`、`g_board.hall_state`、`speed_fb_rpm`、`hall_lead`、霍尔接线 |
| 能转但速度环没反应 | `spd_en=0`（默认电流模式）、`MOTOR_CONTROL_MODE` |
| 反转异常 | `dir_inv`、`MOTOR_CURRENT_SIGN`、Hall 相序 |
| 报 OCP | `stop_reason=2/6`、`fault_code=1/5`、`MOTOR_SHORT_VREF_N8` |
| 报 Hall lost | `fault_code=3`、Hall 边沿、`MOTOR_HALL_ADV_*`、转速上限 |
| ISR 溢出 | `g_board.isr_ovf`、`isr_cyc_max` 接近 `BOARD_ISR_CYC_LIMIT`；考虑 12 kHz 或 RAM 模式 |
| 电流波形差/Id 波动大 | 电流环增益、`eang_ofs`、`hall_adv_deg10`、是否缺少 d/q 解耦 |

---

## 11. RAM / Flash 运行模式

`User/inc/board_cfg.h`：

```c
#define BOARD_ISR_IN_RAM  (0)   /* 0=Flash 运行，1=SRAM 运行 */
```

- `0`：`RAM_FN` 为空，ISR 热函数在 Flash 执行。16 kHz 下 `cycm` 约 2500/3000，余量偏小；链接报 `L6314W`（RAMCODE1 空段）是正常的。
- `1`：`RAM_FN` 把 ISR 热函数放到 `RAMCODE1` 段，启动时从 Flash 拷贝到 SRAM 执行，取指无等待；调试时 Keil 响应会变慢。
- 工程固定使用 `MDK-ARM/HallFOC_MD220_ram.sct`，`RAMCODE1` 位于 `0x20000600`，大小 2.5 KB，两种模式共用。
- 修改后需要 Rebuild。

---

## 12. 一句话总结

**图里的双环结构在本工程是完整的**：速度环（2 ms，`board_spd.c`）→ Iq 指令 → 电流环（16 kHz，`board_il.c`）→ Ud/Uq → 反 Park → SVPWM（`board_svm.c`）→ TIM1。  
**图里没有的**是 I-f 启动、两相电流重构、Hall 角度加工、保护状态机和固定点细节；这些是本工程真正需要花时间理解的部分。
