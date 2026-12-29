# HallFOC_MD220 有感 FOC 学习笔记（对照源码 + 公式）

> 工程路径：`HallFOC_MD220/`  
> 芯片/驱动：YS32MD220（合封预驱），板级霍尔有感，**无 SMO 无感观测器**。  
> 目标：把「每一块代码在干什么」和「背后公式」对上号，方便你对照 Keil 工程自学。

---

## 0. 先建立一张总图

有感 FOC 的核心不是“速度环”，而是：

1. **知道转子电角度** \(\theta_e\)（这里用 3 霍尔 + 插值）  
2. **在 \(\theta_e\) 上做电流矢量控制**（Clarke → Park → Id/Iq PI → 合成电压 → SVPWM）  
3. （可选）**外环用速度环产生 \(i_q^*\)**

本工程状态机：

```
run_req=0 停机
    │
run_req=1
    ▼
┌─────────────────┐
│  I-f 开环启动    │  s_ol=1, foc_lock=0
│  角度自增 + 电流环│  iq 固定拉转；spd_ref 不生效
└────────┬────────┘
         │ Hall 转速够 + 确认时间
         ▼
┌─────────────────┐
│  Hall 有感闭环   │  foc_lock=1, s_ol=0
│  角=Hall插值     │  电流环 + 速度环追 spd_ref
└─────────────────┘
```

串口 CSV：`ms,run,lock,hfb,iqref,sref,ovf`  
- **`lock=0`**：开环启动段  
- **`lock=1`**：**有感闭环**（你要调 `spd_ref` 必须在这里）

---

## 1. 源文件地图（读代码按这个顺序）

| 文件 | 职责 | 建议阅读顺序 |
|------|------|-------------|
| `User/inc/board_cfg.h` | 所有可调宏：极对数、PI、I-f、切环、PWM | ① |
| `User/src/main.c` | 时钟、外设初始化、主循环 | ② |
| `User/src/ys32md220_it.c` + `board_isrtim.c` | ADC 注入完成 → 调 `AppStage_OnPwm` | ③ |
| `User/src/board_hall.c` | 读 HU/HV/HW → `hall_state` 1..6 | ④ |
| `User/src/app_stage.c` | **总控**：角度来源、I-f、切环、Iq/Id 指令 | ⑤ |
| `User/src/board_spd.c` | Hall 边沿 → 机械转速；速度 PI → `iq_cmd` | ⑥ |
| `User/src/board_il.c` | **电流环**：Clarke/Park/PI → SVPWM | ⑦ |
| `User/src/board_pi.c` | 通用 Q15 PI（抗饱和） | ⑧ |
| `User/src/board_svm.c` | 查表 sin/cos + 七段 SVPWM 写 CCR | ⑨ |
| `User/src/board_adc.c` | 相电流、母线采样与偏置 | ⑩ |
| `User/src/board_pwm.c` | TIM1 互补 PWM、死区、MOE | ⑪ |
| `User/src/board_comp.c` | 硬件过流比较器 | ⑫ |
| `User/src/board_uart.c` | 非阻塞 CSV 遥测 | ⑬ |

Watch 里常用变量（`app_stage.c` 顶部）：

| 变量 | 含义 |
|------|------|
| `run_req` | 1=请求运行 |
| `spd_ref` | 速度给定（机械 rpm），**仅 lock=1 生效** |
| `spd_en` | 1=速度环开；0=改用 `iq_ref` 直接给电流环 |
| `iq_ref` | 电流给定（也作遥测回读） |
| `foc_lock` | 1=Hall 闭环 |
| `eang_ofs` | 霍尔扇区角与真实 d 轴的微调偏置 |
| `dir_inv` / `hall_lead` | 转向、霍尔超前扇区 |

---

## 2. 定点数约定（整份代码的“单位制”）

MCU 不用浮点算 FOC，统一用定点数：

### 2.1 角度 Q16

一整圈电角度 = \(2^{16}=65536\) 计数。

\[
\theta_{\text{Q16}} = \theta_{\text{rad}}\cdot\frac{65536}{2\pi}
= \theta_{\text{deg}}\cdot\frac{65536}{360}
\]

常用常量（`app_stage.c`）：

- `DEG60_Q16 = 10923` → \(60^\circ\)  
- `DEG90_Q16 = 16384` → \(90^\circ\)

### 2.2 幅值 Q15

正弦表、电流变换里 \(\sin/\cos\) 约在 \([-32767,32767]\)，对应 \([-1,1]\)。

乘法后常 `>>15`，等价于 Q15×Q15→Q15。

### 2.3 PI 内部

`board_pi.c`：`out = (Kp·err + sum) >> 15`，积分累加在 `sum`（放大了 \(2^{15}\)）。

---

## 3. 实时骨架：谁在什么时候跑？

```
SysTick 1ms ──► AppStage_On1ms()
                 ├─ Hall 轮询 / 边沿计数
                 ├─ 速度环 BoardSpd_Run（仅 foc_lock=1）
                 └─ S5_TryHandoff（切环判决）

ADC 注入完成 ISR（≈每个 PWM）──► AppStage_OnPwm()
                 ├─ 更新角度 s_ang（I-f 自增 或 Hall 插值）
                 └─ 每隔 1 个 PWM：BoardIl_Step（电流环）
```

PWM 频率：`BOARD_PWM_FREQ_KHZ = 8` → 8 kHz。  
电流环约 4 kHz（`s_pwm_div & 1` 隔拍）。  
速度环：`BOARD_SPD_PERIOD_MS = 10` → 100 Hz。

**学习要点**：内环快（电流）、外环慢（速度），和经典教材一致。

---

## 4. 霍尔传感器与电角度（有感的心脏）

### 4.1 硬件读入 — `board_hall.c`

三路数字霍尔组合成 `hall_state ∈ {1,2,3,4,5,6}`（0/7 非法）。  
合法状态对应一个电周期内的 **6 个扇区**，每扇区电角度 \(60^\circ\)。

### 4.2 扇区 → 步进 — `S3_HallToStep()`

```c
step = (s_map[st] + hall_lead) % 6;
if (dir_inv) step = (6 - step) % 6;
```

- `s_map[]`：霍尔编码到 0..5 扇区的查表  
- `hall_lead`：人为超前几个扇区（补偿延迟/安装）  
- `dir_inv`：反向

### 4.3 步进 → d 轴角 — `S3_StepToDAxis()`

\[
\theta_{q,\text{sector}} = \text{step}\cdot 60^\circ_{\text{Q16}} + \texttt{BOARD\_S3\_SVM\_Q\_OFS}
\]

再减（或加）\(90^\circ\) 得到 **d 轴角**（本工程默认 `dq_rot=0` 走减 90°）：

\[
\theta_d = \theta_{q,\text{sector}} - 90^\circ
\]

为什么要 `BOARD_S3_SVM_Q_OFS`？  
注释写明：SVM 的 \(\theta=0\) 对应的矢量不是“教科书零点”，与六步矢量表对齐时要减 \(120^\circ\)（代码里 `65536-21845`）。

最终用于控制的角度还要加 Watch 微调：

\[
\theta = \theta_d + \texttt{eang\_ofs}
\]

### 4.4 扇区内插值 — `HallAngInterp()`（闭环角度）

霍尔只在扇区边界跳变，扇区内用**上一扇区周期**做线性插值，得到更平滑的 \(\theta\)：

\[
\theta(t) = \theta_{\text{base}} + 60^\circ\cdot\frac{\Delta t}{T_{\text{扇区}}}
\]

其中 \(\Delta t\)、\(T\) 用 `g_board.jeoseq_count`（PWM 节拍）计量。

**对应代码**：`app_stage.c` → `HallAngInterp`。  
闭环时：

```c
s_hall_ang = HallAngInterp(s_step);
s_ang = s_hall_ang + s_cl_ofs;   // 切环瞬间保持角度连续
```

`s_cl_ofs`：I-f 切到 Hall 时，把开环角与 Hall 角的差存下来，避免角度跳变导致电流冲击。

---

## 5. 转速测量 — `board_spd.c`

### 5.1 从边沿到机械转速

三霍尔 120°：每个**电周期**有 **6 次有效边沿**。

设：

- \(f_{\text{tick}} =\) PWM 频率（`SPD_TICK_HZ`）  
- \(\Delta t =\) 相邻有效边沿间隔（tick 数）  
- \(P_p =\) 极对数 `BOARD_POLE_PAIRS`（本机 **2**）  
- \(N_{\text{edge}}=6\)

则：

\[
f_{\text{edge}}=\frac{f_{\text{tick}}}{\Delta t},\quad
f_e=\frac{f_{\text{edge}}}{6},\quad
f_m=\frac{f_e}{P_p}
\]

\[
n_{\text{mech}}\,[\text{rpm}]
= 60\,f_m
= \frac{60\cdot f_{\text{tick}}}{\Delta t\cdot 6\cdot P_p}
= \frac{10\cdot f_{\text{tick}}}{\Delta t\cdot P_p}
\quad\text{（代码里的形式）}
\]

```c
rpm = (10u * SPD_TICK_HZ) / (dt * BOARD_POLE_PAIRS);
```

**换电机时**：改 `BOARD_POLE_PAIRS`（以及合理的 `rpm` 上限），**不要改 6 边沿几何**（除非不是标准 120° 三霍尔）。

### 5.2 滤波与野值

- 一阶 LPF：`spd_fb = (7*spd_fb + rpm)/8`  
- 限制单次跳变，抑制假短边沿  
- 超时无边沿则衰减 `spd_fb`

### 5.3 速度环 PI → \(i_q^*\)

仅当 `foc_lock=1` 时 `BoardSpd_Run(1)`：

\[
e = n^* - n_{\text{fb}},\quad
i_q^* = \mathrm{PI}(e)
\]

再经斜率限制（`BOARD_SPD_IQ_SLEW`）、过速削弱、HOLD 托底等工程处理。  
输出在 `g_spd.iq_cmd`，由 `IqCmd()` 读出送给电流环。

低速区（`ref/fb < BOARD_SPD_LOW_RPM`）有 **前馈 FF_LOW / 驱动地板 LOW_MIN**，但必须带门控：

- **仅欠速**（`err ≳ 0`）才加 FF / 地板；且按 `ref/LOW_RPM` 比例缩小（`sref=200` → FF≈36，不是死板 90）  
- **过速**（`err < -40`）立刻允许负 Iq 制动，并关掉 FF  
- 踩坑：若 `sref<500` 时无条件 `out_min=0` + `FF=90`，会出现 CSV：`sref=200` 但 `iqref≈90`、`hfb` 一路飙升

**注意**：`spd_ref`（Watch）每 1 ms 写入 `g_spd.spd_ref`，但 **只有 lock=1 才进 PI**。  
I-f 阶段改 `spd_ref` 不会改变开环电角速度。

---

## 6. I-f 开环启动 — 为什么要先开环？

静止时霍尔扇区已知，但：

- 低速边沿稀疏，转速反馈差  
- 直接大力矩闭环容易抖/失步  

所以用 **I-f（current–frequency）**：

1. **Align**：固定角度，加 \(i_d\)（`BOARD_S4_OL_ALIGN_ID`），把转子拉到已知位置  
2. **Pull**：很小电角速度 `PULL_RPM` + 固定 \(i_q\)  
3. **Accel**：电角速度爬到 `BOARD_S5_OL_CMD_RPM`  
4. Hall 转速稳定超过 `HANDOFF` → `S5_LockSnap()` 切闭环

### 6.1 开环角增量 — `Ol_Dth()`

机械转速指令 \(n\)（rpm）→ 每个 PWM 的电角度增量：

\[
\Delta\theta_{\text{Q16}}
= \frac{n\cdot P_p\cdot 65536}{30\cdot f_{\text{pwm}}}
\]

推导：  
\(f_m=n/60\)，\(f_e=P_p f_m\)，每秒角度增量 \(f_e\cdot 65536\)，再除以 \(f_{\text{pwm}}\)。

```c
dth = (rpm * Pp * 65536) / (30 * PWM_HZ);
s_ang += dth;   // 每个 PWM
```

此时 Park 用的仍是 `s_ang`，但 **不是霍尔角**，所以叫开环角；电流环照样工作（跟踪固定 \(i_q\)）。

### 6.2 切环 — `S5_TryHandoff()` / `S5_LockSnap()`

条件（简化）：

- `s_ol_run_ms ≥ OL_MIN_MS`  
- `hall_valid`  
- 滤波后 `hfb ≥ OL_HANDOFF_RPM` 持续 `OL_LOCK_MS`

切环动作：

- `foc_lock=1`, `s_ol=0`  
- `BoardSpd_Seed(fb, iq0)`：速度环初值不要从 0 蹦  
- `s_cl_ofs_need=1`：下一拍对齐开环角与 Hall 角  

掉速严重（`hfb < DROP`）可 `S5_UnlockToOl()` 退回 I-f。

---

## 7. 电流环全拆解 — `board_il.c`

入口：`BoardIl_Step(iu, iv, e_ang)`  
`iu/iv`：两相电流（第三相由 \(i_u+i_v+i_w=0\) 隐含）。

### 7.1 Clarke（等幅值形式，本代码实现）

代码：

```c
ialpha = iu;
ibeta  = (1/√3)*(iu + 2*iv);   // Q16 常数 ONE_DIV_SQRT3=37837
```

对应：

\[
i_\alpha = i_u
\]

\[
i_\beta = \frac{1}{\sqrt{3}}(i_u + 2 i_v)
= \frac{1}{\sqrt{3}}(i_u - i_w)
\quad (i_w=-i_u-i_v)
\]

### 7.2 Park（转到转子 d-q）

\[
\begin{bmatrix} i_d \\ i_q \end{bmatrix}
=
\begin{bmatrix}
\cos\theta & \sin\theta \\
-\sin\theta & \cos\theta
\end{bmatrix}
\begin{bmatrix} i_\alpha \\ i_\beta \end{bmatrix}
\]

代码（Q15）：

```c
id = ( ialpha*cs + ibeta*sn ) >> 15;
iq = (-ialpha*sn + ibeta*cs ) >> 15;
```

\(\theta=\) `e_ang`（有感时为 Hall 角；I-f 时为开环角）。

物理意义（同步电机）：

- \(i_q\)：产生转矩的分量（近似 \(T_e \propto \psi_f i_q\)）  
- \(i_d\)：励磁/弱磁分量；正常巡航期望 \(i_d^*\approx 0\)

### 7.3 Id / Iq 两个 PI

\[
u_d = \mathrm{PI}_d(i_d^* - i_d),\quad
u_q = \mathrm{PI}_q(i_q^* - i_q)
\]

增益：`BOARD_PI_ID_KP/KI`、`BOARD_PI_IQ_KP/KI`（`board_cfg.h`）。

`board_pi.c` 抗饱和（简写）：

\[
u_{\text{raw}} = K_p e + I_{\text{sum}}
\]
饱和后用 \(K_c\) 回灌修正积分，减轻 windup。

输出限幅与 `BOARD_IL_PCT_MAX`（约 80% 母线利用率）相关。

### 7.4 从 \(u_d,u_q\) 到 SVPWM

本实现不是严格 InvPark 再 SVM，而是：

1. 用幅值近似得到调制百分比 `percent`  
2. `dq_ang ≈ atan2(u_q, u_d)`  
3. `svm_ang = e_ang + dq_ang`  
4. `BoardSvm_UsOut(percent, svm_ang)` 输出三相占空比  

等价思想：在转子坐标系算出电压矢量的**幅角+幅值**，再在静止坐标系用 SVPWM 实现。

### 7.5 \(i_d^* / i_q^*\) 从哪来？ — `IdCmd()` / `IqCmd()`

| 阶段 | \(i_d^*\) | \(i_q^*\) |
|------|-----------|-----------|
| Align | 斜坡到 ALIGN_ID | 0 |
| I-f 拉转 | 0 | ±texttt{PULL_IQ}` |
| 闭环 + `spd_en=1` | 弱磁时负值 | `g_spd.iq_cmd`（速度环） |
| 闭环 + `spd_en=0` | 同上 | Watch 的 `iq_ref` |

弱磁（`IdCmd`）：转速高于 `FW_START_RPM` 时

\[
i_d^* = -I_{d\max}\cdot\frac{n - n_{\text{start}}}{n_{\text{span}}}
\]

腾出电压余量给 \(i_q\)，减轻高速 OCP。

---

## 8. SVPWM 要点 — `board_svm.c`

1. `BoardSvm_CalSinCos`：Q16 角 → 查表 sin/cos（Q15）  
2. 构造与三相相关的中间量，判断扇区  
3. 计算各相 CCR，写入中心对齐 PWM  

你学习时先建立概念：

\[
\vec{u}_{s} = u_\alpha + j u_\beta
= |\vec{u}|\angle\theta_{\text{svm}}
\]

SVPWM 用相邻两基本矢量 + 零矢量平均出这个 \(\vec{u}_s\)。  
细节可对照 `BoardSvm_UsOut` 与 `s_vec_map` / `s_ccr_map`。

---

## 9. 双环串联（你要牢记的控制结构）

```
                spd_en=1
spd_ref ──► 速度PI ──► iq_ref ──┐
                                 ├──► 电流PI ──► Ud,Uq ──► SVPWM ──► 电机
id_ref (0/弱磁) ────────────────┘         ▲
                                          │
                              iu,iv, θ_hall(有感)
```

- **电流环**：跟踪快，决定转矩是否跟得上 \(i_q^*\)  
- **速度环**：慢，决定 \(i_q^*\)  
- **有感**：提供 \(\theta\)，否则 Park 错了，电流环再好也产生不了正确转矩

只做电流环实验：

1. `foc_lock=1` 之后（或固定角度实验）  
2. `spd_en = 0`  
3. 改 `iq_ref`，观察转矩/转速变化  

---

## 10. 保护与其它模块（简表）

| 模块 | 作用 |
|------|------|
| `board_adc.c` | 采样 IU/IV/Udc；启动前电流偏置校准 |
| `board_comp.c` | 硬件过流 → Break；可 blank 后恢复 |
| `board_pwm.c` | 死区、MOE、六步/三相使能 |
| `board_uart.c` | 200 ms 周期 CSV，不阻塞 FOC |
| `soft_oc` | 软件过流计数（大电流持续） |

`ovf`：ISR 超时标志。电流环过重会置位；本工程用隔拍电流环减轻。

---

## 11. 关键宏（调参入口）— `board_cfg.h`

### 电机

- `BOARD_POLE_PAIRS`：极对数（本机 2）  
- `BOARD_MOTOR_RS_OHM` / `LS_MH`：模型参数（当前环主要靠 PI，未做完整解耦）

### 电流环

- `BOARD_PI_ID_KP/KI`, `BOARD_PI_IQ_KP/KI`  
- `BOARD_IL_PCT_MAX`：电压利用率上限  

### 速度环

- `BOARD_PI_SPD_KP/KI`  
- `BOARD_SPD_IQ_MAX/HOLD/SLEW`  
- `BOARD_SPD_REF_DEFAULT`  

### 启动 / 切环

- `BOARD_S4_OL_*`：I-f  
- `BOARD_S5_OL_HANDOFF_RPM` / `OL_LOCK_MS` / `OL_CMD_RPM`  

### 弱磁

- `BOARD_FW_START_RPM` / `FW_ID_MAX` / `FW_RPM_SPAN`  

---

## 12. 建议学习路径（动手）

1. **只看遥测**：`run_req=1`，观察 `lock` 从 0→1，`hfb` 爬升。  
2. **理解角度**：Watch `eang_ofs`，轻微改动，看是否更顺/更抖。  
3. **只玩电流环**：`spd_en=0`，阶跃 `iq_ref`，体会转矩。  
4. **再开速度环**：`spd_en=1`，阶跃 `spd_ref`，看 `iqref` 与 `hfb`。  
5. **对照公式**：在 `BoardIl_Step` 断点看 `id/iq/ud/uq`。  
6. **换极对数思想实验**：明白 Pp 错会同时错转速标尺与 I-f `dth`。

---

## 13. 代码 ↔ 公式速查表

| 物理量 | 公式 / 关系 | 代码位置 |
|--------|-------------|----------|
| 电角度扇区 | \(60^\circ\times\text{step}\) | `S3_StepToDAxis` |
| Hall 插值角 | \(\theta_b+60^\circ\cdot\Delta t/T\) | `HallAngInterp` |
| 机械转速 | \(n=10 f_{\text{tick}}/(dt\cdot P_p)\) | `BoardSpd_OnHallEdge` |
| I-f 角增量 | \(\Delta\theta=n P_p 65536/(30 f_{\text{pwm}})\) | `Ol_Dth` |
| Clarke | \(i_\alpha=i_u,\; i_\beta=(i_u+2i_v)/\sqrt{3}\) | `BoardIl_Step` |
| Park | \(i_d,i_q=R(\theta)[i_\alpha;i_\beta]\) | `BoardIl_Step` |
| 电流 PI | \(u_{dq}=\mathrm{PI}(i^*-i)\) | `BoardPi_Run` |
| 速度 PI | \(i_q^*=\mathrm{PI}(n^*-n)\) | `BoardSpd_Run` |
| 弱磁 | \(i_d^*\propto -(n-n_0)\) | `IdCmd` |
| SVPWM | \(U_s\angle(\theta_e+\angle u_{dq})\) | `BoardSvm_UsOut` |

---

## 14. 你现在这版工程的“一句话总结”

**HallFOC_MD220 = 用三霍尔得到电角度，用经典 Id/Iq 电流环做有感 FOC；用 I-f 解决起动；起动成功后速度环产生 \(i_q^*\) 调速。**

没有 SMO，不靠反电动势观测；有感路径全部在 `app_stage`（角）+ `board_il`（流）+ `board_spd`（速）。

---

## 15. 延伸阅读（概念，不必一次啃完）

1. Clarke / Park 变换的功率不变与等幅值两种归一化  
2. SVPWM 与 SPWM 的电压利用率差异  
3. PI 抗饱和（back-calculation vs clamping）  
4. I-f / V/f / 滑频起动比较  
5. 弱磁区 \(i_d\) 与电压圆、电流圆约束  

---

*文档版本：对照 HallFOC_MD220 还原后的 Pp=2 基线整理。若你改了 `board_cfg.h` 宏，以工程里当前值为准。*
