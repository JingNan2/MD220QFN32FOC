/**
  ******************************************************************************
  * @file    motor_param.h
  * @brief   电机/控制参数
  *          
  * 单位约定：
  *   rpm = 机械转速（极对数 Pp=2）
  *   deg = 电角度
  *   PU  = 标幺值（在 board_cfg.h 中折算成 Q15/Q16）
  *   CNT = ADC 电流计数（q 轴指令/反馈）
  ******************************************************************************
  */
#ifndef __MOTOR_PARAM_H
#define __MOTOR_PARAM_H

/* ============================== 1. PWM ================================== */
#define MOTOR_PWM_KHZ                 (16u)     /* 载波频率 16 kHz */
#define MOTOR_DEADTIME_US             (0.45f)   /* 死区 0.45us（官方 uPWM_DTim），约 22 个 48MHz 计数 */
#define MOTOR_ADC_TRG_DELTA           (10u)     /* ADC 触发点：周期结束前 10 个计数 */

/* ============================== 2. 电机 ================================= */
#define MOTOR_POLE_PAIRS              (2u)      /* 极对数 */
#define MOTOR_CURRENT_SIGN            (1)       /* 电流方向：1=偏置-原始，-1=原始-偏置 */

/* ============================== 3. 电流环 =============================== */
/* 新电流环 PI（物理参数整定，替代旧 Q15_PU>>15 方案——旧方案对 ADC counts 误差
   比例增益只有 ~0.0087Ω、带宽仅几 Hz，转速一高电流跟不上导致过流）。
   控制器物理模型：Kp = 2π·BW·L，Ki = 2π·BW·Rs，按母线 Udc/√3 折算到 Q15 电压。
   Rs / L 未实测前请用保守值；知道实测相电感后改 L_MH 再提带宽。 */
#define MOTOR_PHASE_R_OHM             (1.5f)    /* 相电阻 Ω（未实测估计值，取偏保守） */
#define MOTOR_PHASE_L_MH              (4.4f)    /* 相电感 mH（未实测估计值；统一供电流环 Kp 与 d/q 解耦前馈使用） */
#define MOTOR_CUR_BW_HZ               (80.0f)   /* 电流环初始目标带宽 Hz（台架保守起步值，RAM 可实时调 cur_kp_q4/cur_ki_q8） */
#define MOTOR_CUR_PI_SCALE            (1.0f)    /* Kp/Ki 统一倍率（试机微调旋钮） */
#define MOTOR_CUR_KC_SHIFT            (7)       /* 矢量限幅抗饱和：每拍回算 256/2^7=0.5 倍差额 */
#define MOTOR_UDC_NOM_V               (24.0f)   /* 电流环 PI 折算参考母线电压 V（按实际母线 24V，原 12V 使增益翻倍自激） */

/* 速度环抗饱和系数（经 BOARD_PI_KC 引用）；旧标幺电流环 Kp/Ki 已删除 */
#define MOTOR_CUR_KC_PU               (0.999f)
#define MOTOR_MOD_MAX_PU              (0.8f)        /* PU16 -> 52428，约 80% 调制深度 */
#define MOTOR_IQ_DEFAULT_CNT          (120)         /* 手动 iq_ref 上电默认值 */

/* 相电流限制单位 A
   MIN：驱动方向最小电流地板，低速/启动时防止输出太小转不起来
   MAX：全局相电流矢量上限，速度环输出上限也取它
   本板 1A ≈ 409.6 counts；0 表示不启用。 */
#define MOTOR_ISET_MIN_A              (0.50f)       /* 最小驱动电流，约 205 counts */
#define MOTOR_ISET_MAX_A              (1.00f)       /* 电流安全上限，约 409 counts；相电流矢量和手动 iq_ref 超过它都自动钳到 ±此值 */

/* ============================== 3b. d/q 解耦 =========================== */
/* 交叉耦合前馈：ud_ff = -we*Ls*iq；uq_ff = +we*Ls*id（仅交叉耦合项，不含反电动势 ψ 项）。
   表贴式电机 Ld≈Lq=Ls，电感统一复用 3 节的 MOTOR_PHASE_L_MH，不再单独维护 LD/LQ 宏。
   编译宏 MOTOR_DECOUPLE_EN=1 时把解耦代码编入固件；运行默认关闭（decouple_user_en=0），
   可用 Web 电机卡片的“d/q 解耦前馈”勾选框手动开启做 A/B 对比（无需重新烧录）。 */
#define MOTOR_DECOUPLE_EN             (1)           /* 1=编入解耦代码（运行默认关闭，可 Web 手动开）；0=完全裁掉 */

/* ============================== 4. 速度环 =============================== */
/* 外环默认模式：0=手动电流，1=速度环；只决定上电默认，运行时仍可改 spd_en */
#define MOTOR_CTRL_MODE_CURRENT       (0)
#define MOTOR_CTRL_MODE_SPEED         (1)
#define MOTOR_CONTROL_MODE            (MOTOR_CTRL_MODE_SPEED)

#define MOTOR_SPD_PERIOD_MS           (2u)          /* 速度环周期 2 ms */
#define MOTOR_SPD_KP_PU               (0.12f)     /* Q15_PU -> 4000 *///(0.1221f)  
#define MOTOR_SPD_KI_PU               (0.003f)   /* Q15_PU -> 100  *///(0.003052f)
#define MOTOR_SPD_DETUNE_RPM          (500)         /* 低于该转速时增益除以 DIV */
#define MOTOR_SPD_DETUNE_DIV          (2u)          /* 低速降增益倍数 */
#define MOTOR_SPD_REF_RPM             (1000)        /* 默认目标转速 */
#define MOTOR_SPD_REF_MAX_RPM         (2000)        /* 目标转速安全上限 rpm：spd_ref 超限（含负向超幅）每 1ms 强制钳回 ±此值，防误填/误点 3000 反电动势冲顶触发保护 */
#define MOTOR_SPD_REF_SLEW            (1)           /* 加速斜坡：每 2ms 加 1rpm，即 500rpm/s */
#define MOTOR_SPD_STOP_SLEW           (12)          /* 减速/停机斜坡：每 2ms 减 12rpm，即 6000rpm/s */
#define MOTOR_SPD_IQ_BRAKE_CNT        (120)         /* 刹车方向最大 iq */
#define MOTOR_SPD_BRAKE_MIN_RPM       (500)         /* 低于该转速只滑行，不主动刹车 */
#define MOTOR_SPD_IQ_FF_CNT           (50)          /* 速度前馈 iq */
#define MOTOR_SPD_IQ_SLEW             (6)           /* 每 2ms 变化 6，即 3000/s */
/* 停机收尾：spd_ref=0 后先由速度环自然刹车，转速降到 DETECT_RPM 以下
   再把电流矢量在 RAMP_MS 内降到 0（相电流正弦幅值逐渐变小），
   电流归零后立即关桥。RAMP_MS=0 表示不启用，spd_ref=0 只做零速保持 */
#define MOTOR_STOP_DETECT_RPM         (30)          /* 判定"已停住"的转速 */
#define MOTOR_STOP_RAMP_MS            (200u)        /* 停机电流收尾时间 */

/* ============================== 5. 霍尔 ================================= */
/* ---- 5.1 霍尔零点偏移 / 相位超前 / 扇区几何补偿 ---- */
/* 霍尔零点偏移（唯一偏移量，Q16 角度计数，65536=360°；与官方 HALL_COMPENSATION 对应）
   已移除原 -120° 与 -90° 坐标偏移并合并到本值，由 ud≈0 校准更新。 */
#define MOTOR_HALL_COMPENSATION       (16318)       /* 霍尔零点偏移，Q16 角度计数 */
#define MOTOR_HALL_ADV_DEG            (0.0f)        /* 超前角上电默认值(度)，运行中可改 hall_adv_deg10；代码内硬限幅30°防误填 */
#define MOTOR_HALL_ADV_REF_RPM        (3000)        /* 到该转速时达到最大超前角 */
#define MOTOR_HALL_ADV_LPF_SHIFT      (3u)          /* 超前角低通，约 8ms @1kHz */
/* 1=按实测静态霍尔扇区几何做分扇区插值（真实起点 ofs + 按真实宽度归一化的角速度斜率 + 真实宽度钳位），
   0=旧版固定每扇区60°插值（运行中也可改 hall_sector_comp_en 做 A/B 对比）。
   2026-12-29 晚：实测本机 1000rpm 稳态 6 个扇区 16kHz 周期（按 step 0..5 顺序）为
   [75, 86, 76, 73, 87, 75] ticks（真实扇区角约 57.2°/65.6°/58.0°/55.7°/66.4°/57.2°，非 60° 等宽）。
   旧算法在 period>64（<1250rpm）时用上一扇区 60°/T 斜率 + 固定 59.65° 钳位，导致窄扇区边沿角度瞬跳约 8°、
   宽扇区平顶卡死约 0.8ms，三相电流不对称、3 次谐波达基波 40%、ud 大幅脉动。
   注意：下面的 ofs 宏表对应默认正向霍尔顺序（1->3->2->6->4->5 映射出的 step 0..5）；若改了霍尔顺序映射，
   需重新稳态测扇区宽度更新本表（或把 MOTOR_HALL_SECTOR_COMP_EN 置 0）。 */
#define MOTOR_HALL_SECTOR_COMP_EN     (1)
/* step 0..5 扇区起点相对 step*DEG60_Q16 的静态偏移（Q16 计数，int16，ofs[0]=0）：
   由 B[k]=round(65536*sum(W[0..k-1])/sum(W))、ofs[k]=B[k]-k*10923 算得，sum(width)==65536 严格成立。 */
#define MOTOR_HALL_STEP_OFS_Q16       { (int16_t)0, (int16_t)-509, (int16_t)508, (int16_t)138, (int16_t)-649, (int16_t)507 }

/* ---- 5.2 霍尔顺序自学习配置（全部集中在这里，按下面 1 -> 2 -> 3 三层选即可） ---- */
/* ==========================================================================
 * 霍尔顺序自学习配置（全部集中在这里，按下面 1 -> 2 -> 3 三层选即可）
 *
 * 第 1 层【总开关】MOTOR_HALL_LEARN_EN：自学习功能开 / 关
 *   = 0：关闭自学习。固件按普通电机运行，上电恢复原工程 run_req=1 自动闭环自启动；
 *        Web 自学习按钮禁用（点了也会被固件拒绝，报“总开关未开启”）。
 *   = 1：开启自学习。上电 run_req=0 原地待命不抢跑，由第 2 层决定怎么开始自学习。
 *
 * 第 2 层【启动/调试方式】MOTOR_HALL_LEARN_START_MODE（EN=1 时有效）
 *   = MOTOR_HALL_LEARN_START_WEB(1)：Web 上位机调试。上电电机不动待命，打开 Web
 *     「霍尔自学习 / 补偿」界面选好方式点「开始自学习」才开始，实时刷新圈数/边沿/候选顺序；
 *     下拉框还可临时改本次方式（不用改宏重编译）。学完停机，顺序留在 RAM，之后可直接用
 *     主界面启动正常电机验证效果。
 *   = MOTOR_HALL_LEARN_START_POWERON(2)：直接上电自学习（脱机，不用开 Web）。上电先待命
 *     AUTO_DELAY_MS 毫秒，然后严格按第 3 层 METHOD 自动自学习一次；学完停机，顺序留 RAM
 *     并按 AUTO_SAVE_FL 决定是否写入 Flash 双槽（0x08006E00 / 0x08006F00）。
 *
 * 第 3 层【学习方式】MOTOR_HALL_LEARN_METHOD（手抓 / 通电强拖）
 *   = MOTOR_HALL_LEARN_METHOD_HAND(1)：手抓（关桥，用手均匀转动转子采集霍尔顺序）。
 *   = MOTOR_HALL_LEARN_METHOD_IF(2)：通电强拖（先 Id 定位，再开环 I-f 慢拖自动旋转采集）。
 *
 * 提示：Keil 重新烧录程序时 Flash Download 请选 Erase Sectors（扇区擦除），勿全片擦除抹掉已学相序。
 * ========================================================================== */

/* ---- 第 1 层：自学习总开关（0=关闭 / 1=开启） ---- */
#define MOTOR_HALL_LEARN_EN                (0u)

/* ---- 第 2 层：自学习启动方式（Web 调试 / 直接上电调试） ---- */
#define MOTOR_HALL_LEARN_START_WEB         (1u)     /* 方式常量：Web 界面手动开始 */
#define MOTOR_HALL_LEARN_START_POWERON     (2u)     /* 方式常量：上电延时后自动开始 */
#define MOTOR_HALL_LEARN_START_MODE        (MOTOR_HALL_LEARN_START_WEB)

/* ---- 第 3 层：学习方式（手抓 / 通电强拖） ---- */
#define MOTOR_HALL_LEARN_METHOD_HAND       (1u)     /* 方式常量：手抓 */
#define MOTOR_HALL_LEARN_METHOD_IF         (2u)     /* 方式常量：通电强拖 */
#define MOTOR_HALL_LEARN_METHOD            (MOTOR_HALL_LEARN_METHOD_IF) /* 默认学习方式 */

/* ---- 通用与上电自动参数 ---- */
#define MOTOR_HALL_LEARN_AUTO_DELAY_MS     (2000u)  /* 直接上电模式：上电延时自动开始时间 ms */
#define MOTOR_HALL_LEARN_LAPS              (3u)     /* 模板闭环后需连续确认的圈数（>=2） */
#define MOTOR_HALL_LEARN_EDGE_MIN_TICKS    (24u)    /* 采集边沿最小间隔 PWM ticks（24=1.5ms 去抖） */
#define MOTOR_HALL_LEARN_AUTO_SAVE_FL      (1u)     /* 自学习成功默认自动写 Flash：1=写，0=只留 RAM */
#define MOTOR_HALL_LEARN_SAVE_COMP_FL      (0u)     /* 仅写顺序时是否连带存补偿：1=存，0=只存顺序（6扇区自学习存 Flash 时强制连带存零偏与扇区表，确保上电自动加载） */

/* ---- 5.2b 6 扇区宽度自学习（闭环稳速实测真实扇区宽度 -> 6 个 ofs -> Flash V2 掉电保存） ----
 * 原理：手抓/I-f 慢拖转速不稳，直接测宽误差大。本功能在闭环 FOC 下加速到 SEC_LEARN_RPM 稳速后，
 *       用 16kHz 边沿精确 tick 连续累计 SEC_LEARN_REVS 个电周期的 6 扇区时长并取算术平均，
 *       按 B[k]=round(65536*cumW/sumW)、ofs[k]=B[k]-k*10923 计算静态扇区偏移（ofs[0]=0），
 *       校验每个扇区宽度在 [40°,80°] 内后启用 hall_sector_comp_en=1；若写 Flash（save=1），
 *       会先停机确认 MOE=0，再连同当前 hall_compensation 和相序一起写入 V2 双槽，上电自动加载。
 * 触发方式：① MOTOR_HALL_LEARN_EN=1 的相序自学习成功后自动接续执行（save 跟随 AUTO_SAVE）；
 *           ② Web「霍尔自学习/补偿」面板点“6扇区偏移自学习”单独执行（无需开 LEARN_EN，用当前相序）。
 * 结束后电机一律停机（MOE=0），验证波形请手动点启动。 */
#define MOTOR_HALL_SEC_LEARN_EN            (1u)     /* 1=启用 6 扇区宽度自学习；0=关闭（相序自学习成功后也不再自动测宽） */
#define MOTOR_HALL_SEC_LEARN_RPM           (1000u)  /* 测宽闭环稳速目标 rpm（范围钳在 300..MOTOR_SPD_REF_MAX_RPM） */
#define MOTOR_HALL_SEC_LEARN_REVS          (12u)    /* 稳速后累计电周期圈数（每圈 6 扇区；12 圈=72 个边沿样本取均值，总样本数上限 240） */

/* ---- 通电强拖专属参数（METHOD = METHOD_IF 时有效） ---- */
#define MOTOR_HALL_LEARN_ALIGN_MS          (300u)   /* 初始 Id 定位时间 ms */
#define MOTOR_HALL_LEARN_ALIGN_ID          (220)    /* 初始定位 Id 电流 counts */
#define MOTOR_HALL_LEARN_PULL_IQ           (200)    /* 慢拖电流 counts（MOTOR_IF_USE_ID=1 时作 Id 拉流） */
#define MOTOR_HALL_LEARN_RPM               (150)    /* 慢拖目标机械转速 rpm（正 step 方向） */
#define MOTOR_HALL_LEARN_RAMP_MS           (800u)   /* 慢拖转速斜坡时间 ms */
#define MOTOR_HALL_LEARN_TIMEOUT_MS        (10000u) /* 通电强拖自学习总超时 ms */

/* ---- 手抓专属参数（METHOD = METHOD_HAND 时有效） ---- */
#define MOTOR_HALL_LEARN_HAND_DIR          (1)      /* 手抓默认拨动方向：1=正向，-1=反向 */
#define MOTOR_HALL_LEARN_HAND_TIMEOUT_MS   (30000u) /* 手转自学习总超时 ms */

/* ---- 派生宏（供内部代码与 Web 兼容读取，无需手动修改） ---- */
#define MOTOR_HALL_LEARN_MODE              ((MOTOR_HALL_LEARN_EN != 0u) ? (MOTOR_HALL_LEARN_METHOD) : 0u)
#define MOTOR_HALL_LEARN_WEB_DEBUG         (((MOTOR_HALL_LEARN_EN != 0u) && (MOTOR_HALL_LEARN_START_MODE == MOTOR_HALL_LEARN_START_WEB)) ? 1u : 0u)

/* ---- 5.3 霍尔零偏粗校准（CAL 强拖观测模式，原 8b 节移入霍尔区） ----
 * 用途：在霍尔顺序已正确的前提下，按模拟角度 Iq 强拖匀速旋转、霍尔仅观测角度差，
 *       计算霍尔零位偏移 hall_compensation 粗值（cal_zero_mean_q16 / cal_zero_coarse_q16）。
 *       Web「霍尔自学习 / 补偿」面板的「零偏粗调」与「一键全流程」的粗零偏步骤会自动
 *       临时把 angle_mode 置 1 使用本模式，无需手动改宏。
 * 特性：不自动切闭环、不自动重试、不写 Flash。MOTOR_CAL_MODE_EN 只是 angle_mode 上电初值。 */
#define MOTOR_CAL_MODE_EN             (0)           /* angle_mode 上电初值：0=正常霍尔模式，1=默认进强拖校准(等 run_req=1) */
#define MOTOR_CAL_RPM                 (200)         /* 校准转速上电默认值 rpm；运行时变量 cal_rpm 可实时改 */
#define MOTOR_CAL_IQ_A                (0.40f)       /* 校准 Iq 强拖电流 A（board_cfg.h 换算为 BOARD_CAL_IQ_CNT） */
#define MOTOR_CAL_RAMP_MS             (300u)        /* Iq 缓升斜坡时间 ms */
#define MOTOR_CAL_TIME_MS             (0u)          /* 校准总运行时限 ms，0=不限时（采够边沿由上位机或手动 run_req=0 停） */
#define MOTOR_CAL_EDGE_TIMEOUT_MS     (1000u)       /* 无霍尔边沿超时判失败 ms */
#define MOTOR_CAL_DIR_MISMATCH_EDGES  (6u)          /* 连续反向霍尔边沿数，达到即判方向不符停机 */

/* ============================== 6. I-f 启动 ============================= */
#define MOTOR_ALIGN_MS                (300u)        /* 对齐时间 */
#define MOTOR_ALIGN_ID_CNT            (220)         /* 对齐 d 轴电流 */
#define MOTOR_PULL_RPM                (50)          /* I-f 强拖转速指令 */
#define MOTOR_PULL_IQ_CNT             (200)         /* I-f 强拖电流 */
#define MOTOR_IF_USE_ID               (1)           /* 1=Id 强拖，0=传统 Iq 强拖 */
#define MOTOR_HANDOFF_RAMP_MS         (150u)        /* 锁相后 Id->Iq 交接时间 */
#define MOTOR_MOTION_RPM              (10)          /* 判定电机开始转动的滤波转速 */
#define MOTOR_MOTION_HOLD_MS          (200u)        /* 检测到转动后等待时间 */
#define MOTOR_DTH_RAMP_MS             (1000u)       /* I-f 角速度爬坡时间(1ms 基准) */
#define MOTOR_DTH_SLEW_DIV            (2u)          /* I-f 角速度爬坡分频(1ms 基准) */
#define MOTOR_LOCK_HOLD_MS            (200u)        /* 锁相后保持电流时间 */
#define MOTOR_OL_MIN_MS               (300u)        /* I-f 最短时间，之后允许切闭环 */
#define MOTOR_OL_CMD_RPM              (150)         /* I-f 强拖角速度指令 */
#define MOTOR_HANDOFF_RPM             (70)          /* 允许切闭环的最低转速 */
#define MOTOR_LOCK_MS                 (50u)         /* 锁相稳定确认时间 */

/* ============================== 7. 保护 ================================= */
#define MOTOR_SOFT_OC_ENABLE          (0)           /* 1=启用 1ms 软件过流后备 */
#define MOTOR_SOFT_OC_CNT             (2000)        /* 软件过流相电流阈值（ADC 计数） */

#define MOTOR_OCP_RECOVER_EN          (0) 									  /* 调参期先关自动重试：过流即停机锁死保留现场 */

/* 硬件短路/过流比较器阈值档位：n/8 Vref，n=1..8
   n 越大阈值越高、越不敏感；实际跳闸电流 ≈ (Vref*n/8)/(Rshunt*放大倍数)。 */
#define MOTOR_SHORT_VREF_N8           (1u)          /* 当前选择 1..8 */
#define MOTOR_SHORT_FILT              (96u)         /* 短路比较器滤波计数 */

/* 电流采样硬件 */
#define MOTOR_RSHUNT_OHM              (0.05f)       /* 相电流采样电阻 */
#define MOTOR_OPA_GAIN                (10.0f)       /* OPA 电流放大倍数 */

/* Udc 母线电压采样与保护 */
#define MOTOR_UDC_R1_KOHM             (10.0f)       /* 上分压电阻，接 Udc */
#define MOTOR_UDC_R2_KOHM             (2.0f)        /* 下分压电阻，接 GND */
#define MOTOR_UDC_ADC_VREF_V          (5.0f)        /* ADC 基准电压，官方 uVref */

#define MOTOR_UDC_OVP_V               (28.0f)       /* 过压保护 28V（ADC 满量程约 30V，设 32V 永不触发） */
#define MOTOR_UDC_LVP_V               (10.0f)       /* 欠压保护 10V */
#define MOTOR_UDC_OVP_REC_V           (27.0f)       /* 过压恢复 27V（预留） */
#define MOTOR_UDC_LVP_REC_V           (11.0f)       /* 欠压恢复 11V（预留） */
#define MOTOR_UDC_FAULT_MS            (5u)          /* 连续 5ms 超限才动作 */
#define MOTOR_UDC_RECOVER_MS          (200u)        /* 回到恢复阈值后稳定 200ms 才清故障 */
#define MOTOR_UDC_AUTO_RESTART        (0)           /* 1=恢复后自动 run_req=1，0=等待用户重启 */

/* 堵转/掉速保护：闭环低于 RPM 持续 MS 记一次，连续 TIMES 次后停机 */
#define MOTOR_STALL_RPM               (60)          /* 掉速判定转速 */
#define MOTOR_STALL_MS                (500u)        /* 连续低于阈值时间 */
#define MOTOR_STALL_TIMES             (3)           /* 连续掉速次数上限，0=无限 */
#define MOTOR_STALL_CLEAR_MS          (5000u)       /* 健康运行多久清零次数 */
#define MOTOR_IF_STALL_EXEMPT_MS      (2000u)       /* I-f 强拖阶段豁免堵转重对齐的时间(ms，从启动起算) */

/* ============================== 8. 调试/测量 ============================ */
/* 1=统计 ISR 周期数（isr_cyc_last/max、isr_ovf、tim14_dms），0=关闭以节省 ISR 时间 */
#define MOTOR_ISR_STATS_ENABLE        (1)

#endif /* __MOTOR_PARAM_H */
