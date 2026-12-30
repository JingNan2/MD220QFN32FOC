/**
  ******************************************************************************
  * @file    board_cfg.h
  * @brief   Board / stage knobs only. ASCII comments.
  *
  * APP_STAGE:
  *   5 = Hall sensored FOC (I-f start -> Hall Park + speed)  <-- current
  *   Sensorless/SMO omitted in this project.
  *
  * Restored: Pp=2 working baseline (I-f lock, climb ~3k).
  ******************************************************************************
  */
#ifndef __BOARD_CFG_H
#define __BOARD_CFG_H

#include "ys32md220.h"
#include "motor_param.h"
/* ---- Stage gate ---- */
#define APP_STAGE                 (5)

/* 中断代码分区（2026-12-30 实测后定版为纯 Flash 模式）：
 * 当前 .sct 无 RW_IRAM2 段、函数无 RAM_HOT，代码全在 Flash 跑。
 * 24kHz 重拍优化定版实测 3000rpm：普通拍中位 ~1391 cycles、边沿重拍峰值 ~1915 cycles
 * （预算 2000，isr_ovf_cnt 增量为 0），总 SRAM 占 1176B（约 28.7%，含 80B 边沿队列）。
 * 若日后做 A/B 试验想恢复 SRAM 热代码：给目标函数加回 RAM_HOT，并在
 * HallFOC_MD220_ram.sct 里恢复 RW_IRAM2 段；BOARD_ISR_IN_RAM=1 同理需配合该段。
 * 注意：24kHz 试验中 IL/霍尔放 RAM 曾出现转速/iq_ref 振荡，纯 Flash 配合冷路径瘦身与
 * 测速延后处理可稳定消除重拍超时，优先维持纯 Flash 方案。 */
#define BOARD_ISR_IN_RAM          (0)

#if (BOARD_ISR_IN_RAM != 0)
#define RAM_FN  __attribute__((section("RAMCODE1")))
#else
#define RAM_FN
#endif

#define RAM_HOT __attribute__((section("RAMCODE1")))

/* 1=ISR 周期统计（TIM14 计时），0=关闭，省 ISR 时间 */
#define BOARD_ISR_STATS_ENABLE    MOTOR_ISR_STATS_ENABLE

/* ---- Parameter entry helpers (compile-time only, zero runtime cost) ----
 * s8Q7 / s16Q2..s16Q15: per-unit -> Qn counts (Q15 uses 32767, keep |x|<=1)
 * u16Deg / s16Deg: degrees -> 65536/rev angle counts
 * Q15_PU / PU16 / DEG10: project aliases
 * These use float constant expressions, so they cannot be used in #if.
 */
#define s8Q7(x)     ((int8_t)(127.0f * (x)))
#define s16Q2(x)    ((int16_t)(4.0f * (x)))
#define s16Q3(x)    ((int16_t)(8.0f * (x)))
#define s16Q4(x)    ((int16_t)(16.0f * (x)))
#define s16Q5(x)    ((int16_t)(32.0f * (x)))
#define s16Q6(x)    ((int16_t)(64.0f * (x)))
#define s16Q7(x)    ((int16_t)(128.0f * (x)))
#define s16Q8(x)    ((int16_t)(256.0f * (x)))
#define s16Q9(x)    ((int16_t)(512.0f * (x)))
#define s16Q10(x)   ((int16_t)(1024.0f * (x)))
#define s16Q11(x)   ((int16_t)(2048.0f * (x)))
#define s16Q12(x)   ((int16_t)(4096.0f * (x)))
#define s16Q13(x)   ((int16_t)(8192.0f * (x)))
#define s16Q14(x)   ((int16_t)(16384.0f * (x)))
#define s16Q15(x)   ((int16_t)(32767.0f * (x)))
#define u16Deg(x)   ((uint16_t)(182.044444f * (x)))
#define s16Deg(x)   ((int16_t)(182.044444f * (x)))

/* Project aliases */
#define Q15_PU(x)   s16Q15(x)
#define PU16(x)     ((uint16_t)(65536.0f * (x)))
#define DEG10(x)    ((int16_t)(10.0f * (x)))

/* ---- 物理量 -> ADC 计数（内部换算，用户不需要关心）----
 * 硬件：Rs=0.05Ω、OPA 放大 10 倍、ADC 5V/12 位
 *   MOTOR_I_MAX_A  = Vref/2/(Gain*Rs) = 5 A（双向可测最大相电流）
 *   MOTOR_CNT_PER_A ≈ 409.6 counts/A
 *   MOTOR_CNT_PER_V ≈ 136.5 counts/V（Udc 经 R1/R2 分压后）
 */
#define MOTOR_ADC_FULL_CNT        (4095.0f)     /* 12 位 ADC 满量程 */
#define MOTOR_UDC_MAX_V \
  (MOTOR_UDC_ADC_VREF_V * ((MOTOR_UDC_R1_KOHM + MOTOR_UDC_R2_KOHM) / MOTOR_UDC_R2_KOHM))
#define MOTOR_I_MAX_A \
  (MOTOR_UDC_ADC_VREF_V / 2.0f / (MOTOR_OPA_GAIN * MOTOR_RSHUNT_OHM))
#define MOTOR_CNT_PER_A \
  (MOTOR_ADC_FULL_CNT / 2.0f / MOTOR_I_MAX_A)
#define MOTOR_CNT_PER_V \
  (MOTOR_ADC_FULL_CNT / MOTOR_UDC_MAX_V)
#define MOTOR_A_TO_CNT(a)         ((int16_t)((a) * MOTOR_CNT_PER_A))
#define MOTOR_V_TO_CNT(v)         ((uint16_t)((v) * MOTOR_CNT_PER_V))

/* Stage1/2 shared */
#define BOARD_S1_SOFT_OC_CNT      ((int16_t)MOTOR_SOFT_OC_CNT)
/* 1 = 1 ms software overcurrent backup, 0 = hardware COMP break only */
#define BOARD_S1_SOFT_OC_ENABLE   MOTOR_SOFT_OC_ENABLE

/* Stage3 current loop: physical PI (Kp = w_bw*L, Ki = w_bw*Rs) -> Q15 voltage per ADC count.
   Fixed-point ISR: P = (KP_Q4*err)>>4; integrator in Q8-of-Q15 units, += KI_STEP_Q8*err per tick.
   Compile-time float only; never used in #if. */
#define BOARD_CUR_Q15_PER_V       (32768.0f * 1.7320508f / MOTOR_UDC_NOM_V)
#define BOARD_CUR_KP_Q15_CNT      (6.2831853f * MOTOR_CUR_BW_HZ * (MOTOR_PHASE_L_MH * 0.001f) \
                                   * BOARD_CUR_Q15_PER_V / MOTOR_CNT_PER_A)
#define BOARD_CUR_KI_Q15_CNT_T    (6.2831853f * MOTOR_CUR_BW_HZ * MOTOR_PHASE_R_OHM \
                                   * BOARD_CUR_Q15_PER_V / MOTOR_CNT_PER_A / \
                                   ((float)BOARD_PWM_FREQ_KHZ * 1000.0f))
#define BOARD_CUR_KP_Q4           ((int32_t)(BOARD_CUR_KP_Q15_CNT * 16.0f * MOTOR_CUR_PI_SCALE + 0.5f))
#define BOARD_CUR_KI_STEP_Q8      ((int32_t)(BOARD_CUR_KI_Q15_CNT_T * 256.0f * MOTOR_CUR_PI_SCALE + 0.5f))
#define BOARD_PI_KC               Q15_PU(MOTOR_CUR_KC_PU)   /* speed PI anti-windup */
#define BOARD_IL_PCT_MAX          PU16(MOTOR_MOD_MAX_PU)    /* 52428, 80% Us */
/* Q16 coefficient numerator: divide by measured Udc ADC counts at 1 ms.
   Voltage full scale is Udc/sqrt(3); current units are ADC counts. */
#define BOARD_DECOUPLE_EN         MOTOR_DECOUPLE_EN
#define BOARD_DECOUPLE_K_NUM(l_mh) \
  ((uint32_t)(65536.0f * 32768.0f * 0.104719755f * MOTOR_POLE_PAIRS * \
              ((l_mh) * 0.001f) * 1.732050808f * MOTOR_CNT_PER_V / MOTOR_CNT_PER_A))
#define BOARD_DECOUPLE_KQ_NUM     BOARD_DECOUPLE_K_NUM(MOTOR_PHASE_L_MH)
#define BOARD_DECOUPLE_KD_NUM     BOARD_DECOUPLE_K_NUM(MOTOR_PHASE_L_MH)
/* 前馈单独限幅：远小于 PI 的 ±26214，避免异常 rpm/电流把电压顶飞 */
#define BOARD_DECOUPLE_LIMIT      ((int32_t)8192)
/* 相电流指令幅值限制（A -> ADC counts） */
#define BOARD_ISET_MIN_CNT        ((int16_t)MOTOR_A_TO_CNT(MOTOR_ISET_MIN_A))
#define BOARD_ISET_MAX_CNT        ((int16_t)MOTOR_A_TO_CNT(MOTOR_ISET_MAX_A))
#define BOARD_IQ_REF_DEFAULT      ((int16_t)MOTOR_IQ_DEFAULT_CNT)
/* 校准模式 Iq 幅值（A -> ADC counts） */
#define BOARD_CAL_IQ_CNT          ((int16_t)MOTOR_A_TO_CNT(MOTOR_CAL_IQ_A))
#define BOARD_IQ_SIGN             (1)
/* Field weaken OFF for tune (set FW_ID_MAX>0 to re-enable) */
#define BOARD_FW_START_RPM        ((int16_t)2200)
#define BOARD_FW_ID_MAX           (0)      /* 0 = no Id weak (plain int: used in #if) */
#define BOARD_FW_RPM_SPAN         (1500)   /* plain int: used in #if */
/*
 * I-f start:
 *  1) align: hold angle, Id current
 *  2) pull:  slow omega @ PULL_RPM until Hall sees motion
 *  3) accel: then ramp omega to handoff
 */
#define BOARD_S4_OL_ALIGN_MS      MOTOR_ALIGN_MS
#define BOARD_S4_OL_ALIGN_ID      ((int16_t)MOTOR_ALIGN_ID_CNT)
#define BOARD_S4_OL_PULL_RPM      ((int16_t)MOTOR_PULL_RPM)
#define BOARD_S4_OL_PULL_IQ       ((int16_t)MOTOR_PULL_IQ_CNT)
/* I-f pull axis:
   0 = legacy Iq pull (Iq sign follows dir_inv)
   1 = Id pull + Id->Iq handoff ramp after lock */
#define BOARD_IF_USE_ID           MOTOR_IF_USE_ID
#define BOARD_HANDOFF_RAMP_MS     MOTOR_HANDOFF_RAMP_MS
#define BOARD_S4_OL_MOTION_RPM    ((int16_t)MOTOR_MOTION_RPM)
#define BOARD_S4_OL_MOTION_HOLD_MS MOTOR_MOTION_HOLD_MS
#define BOARD_S4_OL_DTH_RAMP_MS   MOTOR_DTH_RAMP_MS
#define BOARD_S4_OL_SLEW_DIV      MOTOR_DTH_SLEW_DIV
#define BOARD_S5_LOCK_HOLD_MS     MOTOR_LOCK_HOLD_MS
#define BOARD_S5_OL_MIN_MS        MOTOR_OL_MIN_MS

/*
 * Speed loop: ref ramp + PI (signed, braking allowed) + Iq FF on drive side.
 * Braking channel: out_min=-BRAKE pulls overspeed back to ref.
 * 6-edge rpm average. 2 ms loop (official runs 1 ms): less feedback delay.
 * Gains are scaled for 2 ms, not 10 ms; retune on the bench if needed.
 */
#define BOARD_SPD_PERIOD_MS       MOTOR_SPD_PERIOD_MS
/* Power-on default for the runtime spd_en switch */
#define BOARD_SPD_EN_DEFAULT \
  ((uint8_t)((MOTOR_CONTROL_MODE == MOTOR_CTRL_MODE_SPEED) ? 1u : 0u))
#define BOARD_PI_SPD_KP           Q15_PU(MOTOR_SPD_KP_PU)   /* 4000 */
#define BOARD_PI_SPD_KI           Q15_PU(MOTOR_SPD_KI_PU)   /* 100  */
#define BOARD_SPD_DETUNE_RPM      ((int16_t)MOTOR_SPD_DETUNE_RPM)
#define BOARD_SPD_DETUNE_DIV      MOTOR_SPD_DETUNE_DIV
#define BOARD_SPD_REF_DEFAULT     ((int16_t)MOTOR_SPD_REF_RPM)
#define BOARD_SPD_REF_MAX_RPM     ((int16_t)MOTOR_SPD_REF_MAX_RPM)   /* 目标转速安全上限 */
#define BOARD_SPD_REF_SLEW        ((int16_t)MOTOR_SPD_REF_SLEW)
#define BOARD_SPD_STOP_SLEW       ((int16_t)MOTOR_SPD_STOP_SLEW)
#define BOARD_SPD_IQ_MAX          BOARD_ISET_MAX_CNT   /* 驱动方向上限 = 相电流上限 */
#define BOARD_SPD_IQ_BRAKE        ((int16_t)MOTOR_SPD_IQ_BRAKE_CNT)
#define BOARD_SPD_BRAKE_MIN_RPM   ((int16_t)MOTOR_SPD_BRAKE_MIN_RPM)
#define BOARD_SPD_IQ_FF           ((int16_t)MOTOR_SPD_IQ_FF_CNT)
#define BOARD_SPD_IQ_SLEW         ((int16_t)MOTOR_SPD_IQ_SLEW)
#define BOARD_STOP_DETECT_RPM     ((int16_t)MOTOR_STOP_DETECT_RPM)
#define BOARD_STOP_RAMP_MS        MOTOR_STOP_RAMP_MS

/* 缺相保护参数映射（电流由 A 折算为 ADC 计数） */
#define BOARD_PHASE_LOSS_CURR_K   ((int32_t)MOTOR_PHASE_LOSS_CURR_K)
#define BOARD_PHASE_LOSS_MS       ((uint16_t)MOTOR_PHASE_LOSS_MS)
#define BOARD_PHASE_LOSS_MIN_CNT  (MOTOR_A_TO_CNT(MOTOR_PHASE_LOSS_MIN_CURR_A))

/*
 * Hall phase advance (continuous, speed dependent).
 * Calibration:
 *   1) set hall_adv_deg10 = 0 in Watch, run a steady closed-loop point;
 *   2) adjust hall_compensation until g_il.ud_q15 ~ 0, repeat reverse, average;
 *   3) restore hall_adv_deg10 = 80 (8.0 deg), run 3000 rpm and trim
 *      hall_adv_deg10 until ud_q15 ~ 0 / current waveform is best.
 * Units: 0.1 deg; advance ramps linearly to this value at REF_RPM.
 */
#define BOARD_HALL_ADV_DEG10_DEFAULT DEG10(MOTOR_HALL_ADV_DEG)   /* 上电默认超前角 */
/* 代码内硬限幅 30.0deg (300 x 0.1deg)，防止 Watch 误填过大；非用户调参宏 */
#define BOARD_HALL_ADV_DEG10_MAX     ((int16_t)300)
#define BOARD_HALL_ADV_REF_RPM       MOTOR_HALL_ADV_REF_RPM
#define BOARD_HALL_ADV_LPF_SHIFT     MOTOR_HALL_ADV_LPF_SHIFT
/* 1=use the learned per-sector Hall width for angle base + slope correction */
#define BOARD_HALL_SECTOR_COMP_EN    MOTOR_HALL_SECTOR_COMP_EN

#define BOARD_SYSCLK_HZ           (48000000u)
#define BOARD_PWM_TIM_MHZ         (48u)
/* carrier budget cycles = 48MHz / (BOARD_PWM_FREQ_KHZ*1kHz)：16kHz=3000，24kHz=2000 */
#define BOARD_PWM_FREQ_KHZ        MOTOR_PWM_KHZ
#define BOARD_PWM_DEADTIME_US     MOTOR_DEADTIME_US
#define BOARD_PWM_ADC_TRG_DELTA   MOTOR_ADC_TRG_DELTA

#define BOARD_NVIC_PRIO_TIM1      (0u)
#define BOARD_NVIC_PRIO_ADC       (1u)

#define BOARD_ADC_INJ_LEN         (3u)
#define BOARD_ADC_CH_UDC          (ADC_Channel_2)
#define BOARD_ADC_CH_IU           (ADC_Channel_OPA1)
#define BOARD_ADC_CH_IV           (ADC_Channel_OPA2)
#define BOARD_ADC_SAMPLETIME      (ADC_SampleTime_3_5Cycles)
#define BOARD_ADC_OFFSET_SAMPLES  (256u)

#define BOARD_CUR_SIGN            MOTOR_CURRENT_SIGN

/* Motor: confirmed pole_pairs = 2 */
#define BOARD_POLE_PAIRS          MOTOR_POLE_PAIRS

/* I-f forced cmd; lock uses lower Hall threshold */
#define BOARD_S5_OL_CMD_RPM       ((int16_t)MOTOR_OL_CMD_RPM)
#define BOARD_S5_OL_HANDOFF_RPM   ((int16_t)MOTOR_HANDOFF_RPM)
#define BOARD_IF_STALL_EXEMPT_MS  MOTOR_IF_STALL_EXEMPT_MS
#define BOARD_S5_OL_LOCK_MS       MOTOR_LOCK_MS

#define BOARD_COMP_OCP_ENABLE     (1)
#define BOARD_COMP_OCP_FILT       MOTOR_SHORT_FILT
/* COMP2 短路阈值档位表：n/8 VBG1P2，n=1..8（对应官方 uSHORTP_x_8_VREF） */
#define BOARD_COMP_OCP_VREF_1_8   (1u)
#define BOARD_COMP_OCP_VREF_2_8   (2u)
#define BOARD_COMP_OCP_VREF_3_8   (3u)
#define BOARD_COMP_OCP_VREF_4_8   (4u)
#define BOARD_COMP_OCP_VREF_5_8   (5u)
#define BOARD_COMP_OCP_VREF_6_8   (6u)
#define BOARD_COMP_OCP_VREF_7_8   (7u)
#define BOARD_COMP_OCP_VREF_8_8   (8u)
#define BOARD_COMP_OCP_VREF_N8    (MOTOR_SHORT_VREF_N8)
#if (BOARD_COMP_OCP_VREF_N8 < BOARD_COMP_OCP_VREF_1_8) || \
    (BOARD_COMP_OCP_VREF_N8 > BOARD_COMP_OCP_VREF_8_8)
#error "MOTOR_SHORT_VREF_N8 must be 1..8"
#endif
#define BOARD_COMP_OCP_INP        (COMP2_InputPlus_PA1)

#define BOARD_ISR_CYC_LIMIT \
  ((uint32_t)(BOARD_SYSCLK_HZ / ((uint32_t)BOARD_PWM_FREQ_KHZ * 1000u)))

#define BOARD_HALL_ENABLE         (1)

/* ---- derived ---- */
#define BOARD_PWM_PERIOD \
  ((uint16_t)((BOARD_PWM_TIM_MHZ * 500u) / BOARD_PWM_FREQ_KHZ))
/* 死区：us * MHz = 48MHz 计数（与官方 nPWM_DTim 一致） */
#define BOARD_PWM_DEADTIME \
  ((uint16_t)(BOARD_PWM_DEADTIME_US * (float)BOARD_PWM_TIM_MHZ))

#define BOARD_COMP_N8_TO_INM(n)   ((uint32_t)(0x04u + ((n) - 1u)) << 2)
#define BOARD_COMP_OCP_INM        BOARD_COMP_N8_TO_INM(BOARD_COMP_OCP_VREF_N8)

/* Udc: 电压 -> 12 位 ADC 原始值（换算见 motor_param.h 第 8 节） */
#define BOARD_UDC_OVP_CNT         MOTOR_V_TO_CNT(MOTOR_UDC_OVP_V)
#define BOARD_UDC_OVP_REC_CNT     MOTOR_V_TO_CNT(MOTOR_UDC_OVP_REC_V)
#define BOARD_UDC_LVP_CNT         MOTOR_V_TO_CNT(MOTOR_UDC_LVP_V)
#define BOARD_UDC_LVP_REC_CNT     MOTOR_V_TO_CNT(MOTOR_UDC_LVP_REC_V)

/* ---- FG 转速脉冲输出（PB3 / UART1_TX 复用脚） ---- */
#define BOARD_FG_EN               (MOTOR_FG_EN)
#define BOARD_FG_PPR              (MOTOR_FG_PPR)
#define BOARD_FG_MIN_RPM          (MOTOR_FG_MIN_RPM)
#define BOARD_FG_OPEN_DRAIN       (MOTOR_FG_OPEN_DRAIN)
#define BOARD_FG_POS_LOCK_EN      (MOTOR_FG_POS_LOCK_EN)
#define BOARD_FG_PHASE_Q16        ((uint16_t)(((uint32_t)(MOTOR_FG_PHASE_DEG10) * 65536u) / 3600u))
#define BOARD_NVIC_PRIO_FG        (2u)

#if (BOARD_FG_EN != 0) && (BOARD_FG_EN != 1)
#error "MOTOR_FG_EN must be 0 or 1"
#endif
#if (BOARD_FG_PPR < 1u)
#error "MOTOR_FG_PPR must be >= 1"
#endif
#if (BOARD_FG_MIN_RPM < 1)
#error "MOTOR_FG_MIN_RPM must be >= 1"
#endif
#if (BOARD_FG_POS_LOCK_EN != 0) && (BOARD_FG_POS_LOCK_EN != 1)
#error "MOTOR_FG_POS_LOCK_EN must be 0 or 1"
#endif
#if (MOTOR_FG_PHASE_DEG10 < 0) || (MOTOR_FG_PHASE_DEG10 > 3599)
#error "MOTOR_FG_PHASE_DEG10 must be in 0..3599"
#endif

#endif /* __BOARD_CFG_H */
