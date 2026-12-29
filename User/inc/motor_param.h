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
#define MOTOR_PHASE_L_MH              (4.4f)    /* 相电感 mH（未实测估计值） */
#define MOTOR_CUR_BW_HZ               (250.0f)  /* 电流环目标带宽 Hz（起步 250Hz） */
#define MOTOR_CUR_PI_SCALE            (1.0f)    /* Kp/Ki 统一倍率（试机微调旋钮） */
#define MOTOR_CUR_KC_SHIFT            (7)       /* 矢量限幅抗饱和：每拍回算 256/2^7=0.5 倍差额 */
#define MOTOR_UDC_NOM_V               (12.0f)   /* 电流环 PI 折算参考母线电压 V */

/* 速度环抗饱和系数（经 BOARD_PI_KC 引用）；旧标幺电流环 Kp/Ki 已删除 */
#define MOTOR_CUR_KC_PU               (0.999f)
#define MOTOR_MOD_MAX_PU              (0.8f)        /* PU16 -> 52428，约 80% 调制深度 */
#define MOTOR_IQ_DEFAULT_CNT          (120)         /* 手动 iq_ref 上电默认值 */

/* 相电流限制单位 A
   MIN：驱动方向最小电流地板，低速/启动时防止输出太小转不起来
   MAX：全局相电流矢量上限，速度环输出上限也取它
   本板 1A ≈ 409.6 counts；0 表示不启用。 */
#define MOTOR_ISET_MIN_A              (0.50f)       /* 最小驱动电流，约 102 counts */
#define MOTOR_ISET_MAX_A              (1.00f)       /* 最大相电流，约 327 counts */

/* ============================== 3b. d/q 解耦 =========================== */
/* Cross coupling: ud_ff = -we*Lq*iq; uq_ff = +we*Ld*id.
   Feedforward unloads the PI; the required total voltage does not vanish.
   Ld/Lq below are UNVERIFIED estimates. Confirm phase inductance and Hall
   angle/speed direction before enabling; do not identify L from Ud alone. */
#define MOTOR_DECOUPLE_EN             (0)           /* 1=enable; confirm Ld/Lq before bench use. */
#define MOTOR_LD_MH                   (4.4f)       /* Unverified d-axis inductance, mH. */
#define MOTOR_LQ_MH                   (4.4f)       /* Unverified q-axis inductance, mH. */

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
/* 霍尔零点偏移（唯一偏移量，Q16 角度计数，65536=360°；与官方 HALL_COMPENSATION 对应）
   已移除原 -120° 与 -90° 坐标偏移，此处合并为 16857 保持物理角不变。 */
#define MOTOR_HALL_COMPENSATION       (16857)       /* 霍尔零点偏移，Q16 角度计数 */
#define MOTOR_HALL_ADV_DEG            (0.0f)        /* 超前角上电默认值(度)，运行中可改 hall_adv_deg10；代码内硬限幅30°防误填 */
#define MOTOR_HALL_ADV_REF_RPM        (3000)        /* 到该转速时达到最大超前角 */
#define MOTOR_HALL_ADV_LPF_SHIFT      (3u)          /* 超前角低通，约 8ms @1kHz */
/* 1=按实测霍尔扇区宽度做分扇区分角修正（宽度+斜率），0=固定每扇区60°
   2026-12-29 默认改 0：原自学习在启动仅 18 边沿、转速≥300rpm（I-f 切闭环瞬态）即锁死，
   实测把 1 号扇区宽度错学成 148°（真实约 65°），导致电角度每转卡死并跳变近 90°、id ±0.4A 波动。
   关闭后在板上实测 1600rpm 空载 id std 从 64.8 降到 11.6，电流幅值稳定在 0.27A±0.01A。 */
#define MOTOR_HALL_SECTOR_COMP_EN     (0)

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

/* ============================== 8b. 强拖校准模式 ========================
 * 模拟角度 Iq 强拖 + 独立霍尔角度观测，仅用于确认霍尔顺序/方向/零位，
 * 不自动切闭环、不自动重试、不写 Flash。默认 0 不启用，需人工改宏或
 * 停机时在 Watch 将 angle_mode 置 1，再设 run_req=1 启动。
 */
#define MOTOR_CAL_MODE_EN             (0)           /* 0=正常霍尔启动 1=强拖校准(默认停机等 run_req) */
#define MOTOR_CAL_RPM                 (200)          /* 校准转速上电默认值 rpm；运行变量 cal_rpm 可 Watch 实时改 */
#define MOTOR_CAL_IQ_A                (0.40f)       /* 校准 Iq 电流 A */
#define MOTOR_CAL_RAMP_MS             (300u)        /* Iq 缓升时间 ms */
#define MOTOR_CAL_TIME_MS             (0u)          /* 校准总运行时限 ms，0=不限时(手动 run_req=0 停) */
#define MOTOR_CAL_EDGE_TIMEOUT_MS     (1000u)       /* 无边沿超时 ms */
#define MOTOR_CAL_DIR_MISMATCH_EDGES  (6u)          /* 连续反向边沿判停 */

/* ============================== 9. 调试/测量 ============================ */
/* 1=顺时针手转学习：禁止驱动，三圈一致后保存；0=正常运行加载序列。 */
#define MOTOR_HALL_UART_ONLY          (0)
/* 1=统计 ISR 周期数（isr_cyc_last/max、isr_ovf、tim14_dms），0=关闭以节省 ISR 时间 */
#define MOTOR_ISR_STATS_ENABLE        (1)

#endif /* __MOTOR_PARAM_H */
