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
#define MOTOR_CUR_KP_PU               (0.09156f)    /* Q15_PU -> 3000 */
#define MOTOR_CUR_KI_PU               (0.003663f)   /* Q15_PU -> 120  */
#define MOTOR_CUR_KC_PU               (0.999f)      /* Q15_PU -> 32734，抗饱和系数 */
#define MOTOR_MOD_MAX_PU              (0.8f)        /* PU16 -> 52428，约 80% 调制深度 */
#define MOTOR_IQ_DEFAULT_CNT          (80)         /* 手动 iq_ref 上电默认值 */
#define MOTOR_SVM_OFS_DEG             (120.0f)      /* SVM 零角度与 q 轴的偏移 */

/* 相电流限制单位 A
   MIN：驱动方向最小电流地板，低速/启动时防止输出太小转不起来
   MAX：全局相电流矢量上限，速度环输出上限也取它
   本板 1A ≈ 409.6 counts；0 表示不启用。 */
#define MOTOR_ISET_MIN_A              (0.30f)       /* 最小驱动电流，约 102 counts */
#define MOTOR_ISET_MAX_A              (0.80f)       /* 最大相电流，约 327 counts */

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
#define MOTOR_CONTROL_MODE            (MOTOR_CTRL_MODE_CURRENT)

#define MOTOR_SPD_PERIOD_MS           (2u)          /* 速度环周期 2 ms */
#define MOTOR_SPD_KP_PU               (0.1221f)     /* Q15_PU -> 4000 */
#define MOTOR_SPD_KI_PU               (0.003052f)   /* Q15_PU -> 100  */
#define MOTOR_SPD_DETUNE_RPM          (600)         /* 低于该转速时增益除以 DIV */
#define MOTOR_SPD_DETUNE_DIV          (2u)          /* 低速降增益倍数 */
#define MOTOR_SPD_REF_RPM             (3000)        /* 默认目标转速 */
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
#define MOTOR_HALL_LEAD               (2u)          /* 霍尔扇区粗偏移（单位：60°扇区） */
#define MOTOR_HALL_OFS_Q16            (800)        /* 霍尔零点细偏移，Q16 角度计数 */
#define MOTOR_HALL_ADV_DEG            (7.9f)        /* 最大相位超前角 8° */
#define MOTOR_HALL_ADV_MAX_DEG        (9.0f)        /* 超前角上限 9° */
#define MOTOR_HALL_ADV_REF_RPM        (3000)        /* 到该转速时达到最大超前角 */
#define MOTOR_HALL_ADV_LPF_SHIFT      (3u)          /* 超前角低通，约 8ms @1kHz */

/* ============================== 6. I-f 启动 ============================= */
#define MOTOR_ALIGN_MS                (200u)        /* 对齐时间 */
#define MOTOR_ALIGN_ID_CNT            (220)         /* 对齐 d 轴电流 */
#define MOTOR_PULL_RPM                (50)          /* I-f 强拖转速指令 */
#define MOTOR_PULL_IQ_CNT             (220)         /* I-f 强拖电流 */
#define MOTOR_IF_USE_ID               (1)           /* 1=Id 强拖，0=传统 Iq 强拖 */
#define MOTOR_HANDOFF_RAMP_MS         (150u)        /* 锁相后 Id->Iq 交接时间 */
#define MOTOR_MOTION_RPM              (25)          /* 判定电机开始转动的滤波转速 */
#define MOTOR_MOTION_HOLD_MS          (200u)        /* 检测到转动后等待时间 */
#define MOTOR_DTH_RAMP_MS             (1500u)       /* I-f 角速度爬坡时间 */
#define MOTOR_DTH_SLEW_DIV            (20u)         /* I-f 角速度爬坡分频 */
#define MOTOR_LOCK_HOLD_MS            (200u)        /* 锁相后保持电流时间 */
#define MOTOR_OL_MIN_MS               (300u)        /* I-f 最短时间，之后允许切闭环 */
#define MOTOR_OL_CMD_RPM              (150)         /* I-f 强拖角速度指令 */
#define MOTOR_HANDOFF_RPM             (70)          /* 允许切闭环的最低转速 */
#define MOTOR_DROP_RPM                (30)          /* 闭环掉速判定阈值 */
#define MOTOR_LOCK_MS                 (50u)         /* 锁相稳定确认时间 */

/* ============================== 7. 保护 ================================= */
#define MOTOR_SOFT_OC_ENABLE          (0)           /* 1=启用 1ms 软件过流后备 */
#define MOTOR_SOFT_OC_CNT             (2000)        /* 软件过流相电流阈值（ADC 计数） */

#define MOTOR_OCP_RECOVER_EN          (1) 									  /* 1=硬件OCP自动重试，最多5次；0=停机等人工重启 */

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

#define MOTOR_UDC_OVP_V               (28.0f)       /* 过压保护 28V */
#define MOTOR_UDC_LVP_V               (10.0f)       /* 欠压保护 10V */
#define MOTOR_UDC_OVP_REC_V           (27.0f)       /* 过压恢复 27V（预留） */
#define MOTOR_UDC_LVP_REC_V           (11.0f)       /* 欠压恢复 11V（预留） */
#define MOTOR_UDC_FAULT_MS            (5u)          /* 连续 5ms 超限才动作 */
#define MOTOR_UDC_RECOVER_MS          (200u)        /* 回到恢复阈值后稳定 200ms 才清故障 */
#define MOTOR_UDC_AUTO_RESTART        (1)           /* 1=恢复后自动 run_req=1，0=等待用户重启 */

/* 堵转/掉速保护：闭环低于 RPM 持续 MS 记一次，连续 TIMES 次后停机 */
#define MOTOR_STALL_RPM               (60)          /* 掉速判定转速 */
#define MOTOR_STALL_MS                (500u)        /* 连续低于阈值时间 */
#define MOTOR_STALL_TIMES             (3)           /* 连续掉速次数上限，0=无限 */
#define MOTOR_STALL_CLEAR_MS          (5000u)       /* 健康运行多久清零次数 */

/* ====================== 8. 官方参数，本工程暂未实现 ======================
 * 仅作参考：本工程没有外部 PWM、预充电等对应实现，
 * 不要把下面的值当成已生效的保护。
 */
#define MOTOR_EXTPWM_EN               (0)           /* 外部 PWM 调速（未实现） */
#define MOTOR_BRAKE_CURRENT_A         (0.3f)        /* 刹车电流（未实现） */
#define MOTOR_PRECHARGE_EN            (1)           /* 预充电（未实现） */

/* ============================== 9. 调试/测量 ============================ */
/* 1=统计 ISR 周期数（isr_cyc_last/max、isr_ovf、tim14_dms），0=关闭以节省 ISR 时间 */
#define MOTOR_ISR_STATS_ENABLE        (0)

#endif /* __MOTOR_PARAM_H */
