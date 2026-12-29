# AI 上下文简报 — HallFOC_MD220 有感 FOC 工程

> 用途：把本文档喂给其他 AI 模型即可快速进入本项目上下文。
> 最后更新：2026-12-07，对应提交 30945bf。
> 配合阅读：`docs/OPTIMIZATION.md`（优化路线图）、本仓库代码。

## 1. 硬件与平台

- MCU：YS32MD220，**Cortex-M0，48MHz，无硬件除法器、无 FPU**；Flash 28KB @0x08000000，SRAM 4KB。
- QFN32 封装，电机驱动片上资源：TIM1 三相互补 PWM + ADC 注入采样 + Hall 捕获。
- 编译：Keil MDK AC5（`D:\Soft\Keil\Keil_v5\UV4\UV4.exe` CLI 可编译）。
- **关键硬件教训**：除法全靠 `__aeabi_uidiv` 等软库（单次上百周期），RAM→Flash 跳板调用实测单次 80~100+ 周期。热路径必须：常数除法改乘加移位、除法挪到 1ms 任务、热函数放 RAMCODE1 段。
- 参考库（验证过 16~32kHz 载波可行）：`YS32F031_MD_Lib_V1.1.3_RAM_5V_200RPM11231621`，RAMCODE1 1.5KB 含全部热函数。

## 2. 代码架构（活跃工程 = 本仓库）

```
User/inc/board_cfg.h      — 全部配置宏（增益、阈值、载波频率）
User/src/board_pwm.c      — TIM1 PWM + ADC + Hall 底层，ISR 入口
User/src/board_spd.c      — Hall 边沿测速（窗口平均）+ 速度环 PI
User/src/app_stage.c      — 状态机：对齐→开环(OL)→闭环交接→堵转重启；角度插值；电流环
User/src/board_pi.c       — 通用 PI（kc 抗饱和）
MDK-ARM/HallFOC_MD220_ram.sct — 分散加载，RAMCODE1 段放热函数
```

控制结构：速度环 PI（10ms）→ iq_cmd → 电流环 PI（每 PWM 拍 16kHz）→ SVM（min-max 零序注入 + 2/√3 增益修正 `dev·2535>>14`）→ TIM1。
角度来源：Hall 六扇区 + 边沿间线性插值（`HallAngInterp`，`s_adv_step` 在 1ms 任务里用除法算，ISR 里只累加）。
启动：对齐（id 斜坡）→ OL 开环牵引 iq=220（等效转速 ~300rpm）→ 速度闭环交接（保持电流按目标缩放、下限 80）→ 堵转掉锁时走重启通道。

## 3. UART 遥测协议（16 列 CSV，~20Hz）

`ms,run,lock,hfb,iqref,iqfb,id,uq,sref,ovf,cycm,hmax,ilmax,ocnt,t14,jps`

| 列 | 含义 |
|---|---|
| ms | 时间戳(ms) |
| run/lock | 运行请求 / 闭环锁定标志 |
| hfb | 转速反馈 (mech rpm) |
| iqref/iqfb/id | q 轴电流指令/反馈、d 轴电流 |
| uq | q 轴电压输出（占空比计数，~1500=100%） |
| sref | 目标转速 |
| ovf | ISR 超时溢出计数（应为 0） |
| cycm/hmax/ilmax | ISR 分段周期峰值（TIM14@48MHz 计数；预算=48000/FREQ_kHz） |
| t14 | TIM14 校验值，应恒 48000 |
| jps | 每 ms PWM 拍数（8kHz→8，16kHz→16，健康检查用） |

**判读要点**：iqfb/id 列 ±300 乱跳是 50ms 采样对电频率的**混叠假象**，看 uq 稳定性才是电流环真指标。hfb 与 iqref、uq 联合判断速度环。

## 4. 调参历程（为什么现在是这样）

1. **起点**：原版工程 8kHz 载波、电流环隔拍执行、ISR 峰值 7731 周期（超 8kHz 预算 6000）、软除法遍布热路径。速度环在 3000 转会出现周期性掉速（3300→2530→恢复，周期 ~3s）。
2. **RAM 执行 + 热路径零除法**：热函数移 RAMCODE1；`%6` 窗口、`/600` 对齐斜坡等改乘加移位或挪到 1ms 任务；FW（弱磁）id 路径 `BOARD_FW_ID_MAX=0` 整段编译关闭。ISR 峰值降到 ~3088。
3. **16kHz 载波 + 全速电流环**：载波翻倍（PWM_PERIOD=1500），电流环取消隔拍；`SetCompareUVW`/`EnableAll` 内联寄存器写，砍掉 Flash 跳板。ISR 峰值骤降到 1521/3000（50%）。3000 转全绿。
4. **低速修复四件套**（提交 605b81c）：刹车地板 BRAKE_MIN_RPM=500；重启门限 spd_ref>OL_CMD_RPM(150)；PI 低速 detune（<600rpm 增益 /DIV）；交接保持电流按目标缩放（下限 80）；`cl_ofs` 大偏移清零+小偏移 164/ms 斜坡归零。
5. **200 rpm 振荡排查**：DIV=4 时漏速失速（积分太慢追不上摩擦），DIV=2 时 94↔321 极限环。根因确定为 **6 边沿测速窗在 200rpm 覆盖 150ms 反馈延迟**，而非增益。已改低速段用 2 边沿窗（延迟 ~50ms），**台架复测待做**。

**结论性认知**（避免重复走弯路）：
- 低速振荡第一元凶是测速反馈延迟，不是增益；测速窗不能再加长。
- 200rpm 稳态需 iq≈55~70；iqref<20 就是正在漏速。
- detune 只能 DIV≤2，再大积分追不上摩擦扰动。
- OL 磁场等效 ~300rpm（Ol_Dth 公式分母 30 的原版 2× quirk，常数替换保持逐位一致）。

## 5. 关键配置（board_cfg.h 速查）

- `BOARD_PWM_FREQ_KHZ=16`；派生：ISR 预算=3000 周期、SPD_TICK_HZ=16000、SPD_TIMEOUT_TICKS=4800（仍 300ms）。改载波只需改这一个宏（`edge_ms`、`Ol_Dth` 已有 8/16 分支，24kHz 需补分支）。
- 速度 PI：Kp=10000，Ki=500；<600rpm detune /2。iq 上限 220，刹车地板 -120（>500rpm 才启用）。
- 弱磁：FW_START_RPM=2200，FW_ID_MAX=0（关闭）。
- 交接：OL iq=220，保持下限 80；OL_CMD_RPM=150。

## 6. 当前状态与待办（2026-12-07）

- 3000rpm@16kHz：稳，hfb±9，uq±15，ovf=0，cycm=1521 ✓
- 300rpm：较稳；250rpm：波动偏大
- 200rpm：2 边沿测速窗已改（提交 362d466），**待台架复测**。若残留振荡：①PI 死区 |err|<15 冻结积分；②转速反馈换角度插值微分；③iq 地板 ~45。
- Keil debug 卡死问题未根治（J-Link 插入即死、插拔恢复）：候选删 DebugConfig、Connect under Reset、降 SWD 速、run_req=0 再 debug。
- 中期方向：24kHz 载波（预算 2000 周期，需再抠 ~300）、motor_param.h（Rs/Ld/Ke 接口）、PLL 式速度观测器。

## 7. 台架判读速查

- 健康：hfb 稳定在目标 ±30、uq 波动 <±5%、cycm < 预算 60%、ovf=0、t14=48000、jps=载波/1000。
- 掉锁循环：lock 在 0/1 间反复 + iqref=220 周期性出现 = 交接失败（抛硬币），查交接角与 OL 等效转速。
- 漏速失速：hfb 单调下滑 + iqref<30 + uq 下滑 → 积分太慢或缺 iq 地板。
- 极限环：hfb 大幅周期性摆动 + iqref 反相摆动 → 测速延迟或增益过高。
