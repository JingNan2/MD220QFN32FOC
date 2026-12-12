# I/f 强拖启动实现与三周进度报告

> 历史材料，归档保留。技术内容以 `docs/工程文档.md` 为准（本文部分参数已过期）。

## 一、I/f 强拖是什么

I/f = 电流闭环、频率开环：

- 电流幅值固定（本工程约 220 counts，≈0.54 A）；
- 角度按设定的电频率自己旋转，不用转子位置换相；
- 定子磁场拖着转子同步加速；
- 等 Hall 速度达到阈值，再切到 Hall 闭环。

需要它的原因：静止时反电动势为 0，Hall 只知道 60° 扇区，直接闭环角度误差大，容易反转、摇摆或堵转。

## 二、整体流程

```text
IDLE
  → IF_RUN：对齐（200 ms，角度固定，Id 0→220）
  → IF_RUN：I-f 拖动（角度按 Ol_Dth 递增，电流 220）
  → Hall 速度 ≥70 rpm 且稳定 50 ms
  → HALL_LOCK：锁相保持 200 ms，Id→Iq 交接 150 ms
  → 速度环接管
```

## 三、关键参数

| 参数 | 值 | 作用 |
|---|---|---|
| `BOARD_S4_OL_ALIGN_MS` | 200 ms | 对齐时间 |
| `BOARD_S4_OL_ALIGN_ID` | 220 counts | 对齐 Id |
| `BOARD_S4_OL_PULL_RPM` | 50 | I-f 起始场速（2× 等效约 100 rpm） |
| `BOARD_S4_OL_PULL_IQ` | 220 counts | 拖动电流 |
| `BOARD_IF_USE_ID` | 1 | A 模式：Id 拖动 + Id→Iq 交接 |
| `BOARD_HANDOFF_RAMP_MS` | 150 ms | Id→Iq 交接时间 |
| `BOARD_S4_OL_MOTION_RPM` | 25 rpm | 判断“开始转动”的 Hall 速度 |
| `BOARD_S4_OL_MOTION_HOLD_MS` | 200 ms | 持续转动确认 |
| `BOARD_S4_OL_DTH_RAMP_MS` | 1500 ms | 场速斜坡时间 |
| `BOARD_S4_OL_SLEW_DIV` | 20 | 场速每 20 次调用加 1 rpm |
| `BOARD_S5_OL_MIN_MS` | 300 ms | I-f 最短时间，之后才允许切闭环 |
| `BOARD_S5_OL_HANDOFF_RPM` | 70 rpm | 切闭环速度阈值 |
| `BOARD_S5_OL_LOCK_MS` | 50 ms | 速度稳定确认时间 |
| `BOARD_S5_LOCK_HOLD_MS` | 200 ms | 锁相保持电流时间 |
| `BOARD_SPD_PERIOD_MS` | 2 ms | 速度环周期 |
| `BOARD_SPD_REF_SLEW` | 2 / 2 ms | 速度给定 1000 rpm/s |

> 现有 `Ol_Dth()` 分母是 30（理论 60），所以 I-f 场速是命令值的 2 倍等效；`PULL_RPM=50` 实际约 100 rpm。

## 四、代码实现

### 1. 启动入口

`AppStage_Start()` 进入 `IF_RUN`，角度取 Hall 扇区 + 零点偏移：

```c
AppState_Set(APP_STATE_IF_RUN);
s_if_run_ms = 0u;
s_angle_q16 = (uint16_t)(S3_StepToDAxis(S3_HallToStep(g_board.hall_state))
                         + (uint16_t)eang_ofs);
```

### 2. 对齐：Id 斜坡

`IdCmd()` 在前 200 ms 调 `IdCmd_AlignCurrent()`：

```c
static int16_t IdCmd_AlignCurrent(void)
{
  uint16_t elapsed_ms = s_if_run_ms;
  int32_t id_current;

  if (elapsed_ms > BOARD_S4_OL_ALIGN_MS)
  {
    elapsed_ms = BOARD_S4_OL_ALIGN_MS;
  }
  id_current = ((int32_t)BOARD_S4_OL_ALIGN_ID * (int32_t)elapsed_ms)
               / (int32_t)BOARD_S4_OL_ALIGN_MS;
  return (int16_t)id_current;
}
```

A 模式下对齐结束后：

- `IdCmd()` 返回 `BOARD_S4_OL_PULL_IQ`；
- `IqCmd()` 返回 0；
- 电流矢量在 d 轴，幅值 220。

### 3. 角度推进

`AppPwm_UpdateElectricalAngle()` 在 `IF_RUN` 每个 PWM 周期执行：

```c
if (s_state == APP_STATE_IF_RUN)
{
  s_angle_q16 = (uint16_t)(s_angle_q16 + Ol_Dth());
  s_hall_angle_q16 = s_angle_q16;
}
```

`Ol_Dth()`：

```c
static int16_t Ol_Dth(void)
{
  int32_t rpm = Ol_CmdRpm();
  uint32_t dth;

  if (rpm <= 0)
  {
    return 0;
  }
#if (BOARD_PWM_FREQ_KHZ == 16u)
  dth = ((uint32_t)rpm * 17896u) >> 16;
#elif (BOARD_PWM_FREQ_KHZ == 12u)
  dth = ((uint32_t)rpm * 23861u) >> 16;
#else
  dth = ((uint32_t)rpm * BOARD_POLE_PAIRS * 65536u)
        / (30u * BOARD_PWM_FREQ_KHZ * 1000u);
#endif
  if (dth < 1u) dth = 1u;
  if (dth > 4000u) dth = 4000u;
  return (dir_inv != 0u) ? -(int16_t)dth : (int16_t)dth;
}
```

### 4. 场速斜坡与运动检测

`Ol_CmdRpm()`：

```c
if (s_if_run_ms < BOARD_S4_OL_ALIGN_MS)
{
  s_ol_cmd_rpm = 0;
  return 0;
}

Ol_UpdateMotion();

if (s_ol_motion == 0u)
{
  s_ol_cmd_rpm = BOARD_S4_OL_PULL_RPM;
  return s_ol_cmd_rpm;
}

target_rpm = BOARD_S5_OL_CMD_RPM;
ceiling = Ol_RampCeiling(target_rpm);

if (s_ol_cmd_rpm < ceiling)
{
  if (++s_ol_slew_div >= BOARD_S4_OL_SLEW_DIV)
  {
    s_ol_slew_div = 0u;
    s_ol_cmd_rpm++;
  }
}
```

`Ol_UpdateMotion()` 用 Hall 速度做 7/8 低通，超过 25 rpm 持续 200 ms 就认为“已经转起来”，之后场速从 50 rpm 向 150 rpm 斜坡。

### 5. 判断切闭环

`S5_ServiceIfRun()`：

```c
if (s_if_run_ms < BOARD_S5_OL_MIN_MS) return;
if ((g_board.hall_valid == 0u) || (s_hall_invalid != 0u)) return;
if ((g_spd.speed_fb_rpm * dir_sign) < 0) return;   /* 方向反了不切 */

speed_abs = |g_spd.speed_fb_rpm|;
if (s_hfb_filtered > speed_abs) speed_abs = s_hfb_filtered;

if (speed_abs >= BOARD_S5_OL_HANDOFF_RPM)
{
  if (++s_lock_stable_ms >= BOARD_S5_OL_LOCK_MS)
  {
    S5_LockSnap();
  }
}
else if (s_lock_stable_ms > 0u)
{
  s_lock_stable_ms--;
}
```

### 6. 锁相与交接

`S5_LockSnap()`：

```c
AppState_Set(APP_STATE_HALL_LOCK);
fault_code = FAULT_NONE;

hold_iq = S5_HoldCurrent();
s_handoff_ms = 0u;
s_handoff_id = BOARD_S4_OL_PULL_IQ;
s_handoff_iq = 0;
s_handoff_iq_max = hold_iq;

BoardSpd_Seed(seed_rpm, hold_iq);
s_lock_hold_iq = hold_iq;
s_lock_hold_ms = BOARD_S5_LOCK_HOLD_MS;
s_cl_offset_need = 1u;   /* 首次用 Hall 角计算 OL/Hall 偏移 */
```

A 模式交接（1 ms 任务）：

```c
amp = PULL_IQ + (hold_abs - PULL_IQ) * t / HANDOFF_RAMP_MS;
alpha_q16 = t * 16384 / HANDOFF_RAMP_MS;      /* 0 → 90° */
s_handoff_id = amp * cos(alpha) >> 15;
s_handoff_iq = amp * sin(alpha) >> 15;
if (dir_inv) s_handoff_iq = -s_handoff_iq;
```

效果：电流矢量幅值基本不变，从 d 轴平滑转到 q 轴，不再发生 90° 坐标系跳变。

### 7. 保持与速度环

`App1ms_RunSpeedLoop()`：

```c
if ((s_state == HALL_LOCK) && (spd_en != 0u))
{
  g_spd.speed_ref_rpm = dir_inv ? -spd_ref : spd_ref;

  if (s_lock_hold_ms > 0u)
  {
    s_lock_hold_ms--;
    BoardSpd_Seed(g_spd.speed_fb_rpm, s_lock_hold_iq);
  }
  else
  {
    BoardSpd_Run(1u);
  }
}
```

### 8. 失败回退

Hall 超时/失效：

```c
if (S5_HallLost(speed_abs) != 0u)
{
  g_board.hall_valid = 0u;
  AppFault_Report(FAULT_HALL_LOST);
  S5_UnlockToOl();
}
```

`S5_UnlockToOl()`：

```c
AppState_Set(APP_STATE_IF_RUN);
s_if_run_ms = 0u;
s_ol_motion = 0u;
s_motion_ms = 0u;
BoardIl_Reset();
BoardSpd_Reset();
```

## 五、电流环数据流

I/f 阶段仍然跑同一个 dq 电流环：

```text
Iu/Iv → Clarke → Iα/Iβ → Park(θ_if) → Id/Iq
      → PI → Ud/Uq → 反 Park(θ_if) → Uα/Uβ → SVPWM
```

区别只有：`θ_if` 是 I/f 开环角，不是 Hall 角；切闭环后只换角度源。

## 六、三周进度报告

### 第 1 周（已完成）

**目标**：底层 bring-up + I-f 强拖。

**完成内容**：

1. U/V 相 ADC 电流采样：注入通道、TIM1 触发、零漂校准、极性检查；
2. COMP 过流保护：1/8 VREF 阈值、滤波、TIM1 Break、MOE 关断验证；
3. Hall 输入：PF1/PF0/PB9 上拉输入，1~6 状态校验；
4. SVPWM：TIM1 中心对齐、互补输出、400 ns 死区、相序验证；
5. I-f 强拖：对齐 200 ms、Id 220 counts、场速斜坡、Hall 70 rpm 切闭环验证。

**验收**：电机可平稳起转；ADC/COMP/Hall/PWM 单项验证通过；无过流误触发、无 Hall 0/7 异常。

### 第 2 周（计划）

**目标**：定点运算 + 电流闭环 + Hall 角度。

**内容**：

1. Q15/Q16 定点运算：Clarke、Park、反 Park、SVPWM；
2. 电流环 PI：Id/Iq 双 PI、抗饱和、输出限幅；
3. Hall 角度：6 扇区、插值、零点偏移；
4. I-f→Hall 切换：角度 offset、Id→Iq 交接；
5. 电流波形测试：空载/带载、正反向。

**验收**：300/1000/3000 rpm 下电流跟踪正常，切换不丢锁，无过流。

### 第 3 周（计划）

**目标**：速度环 + 保护 + 调参。

**内容**：

1. 速度环 PI：2 ms 周期、给定斜坡、抗饱和；
2. 相位超前：随速度线性补偿；
3. 启动/停止/反转/故障处理；
4. 台架调参：300/1000/3000 rpm、带载、反向；
5. 文档与测试记录。

**验收**：3000 rpm 稳态波动 ≤±1%，反向正常，过流/Hall 故障可恢复。

## 七、周报怎么写

- 第 1 周只写“底层 + 强拖”；
- 定点运算/PI 属于第 2 周，不写成本周已完成；
- 提前做的内容可以写成“已提前启动/技术储备”，但不作为本周验收项；
- 每项加“怎么验证”，比只写“完成配置”可信。
