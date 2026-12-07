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

/* ---- Stage gate ---- */
#define APP_STAGE                 (5)

/* hot ISR path executes from zero-wait SRAM (scatter region RAMCODE1) */
#define RAM_FN  __attribute__((section("RAMCODE1")))

/* Stage1/2 shared */
#define BOARD_S1_DUTY_PCT         (6u)
#define BOARD_S1_SOFT_OC_CNT      (2000)            /* Hall cruise @1.8k */
#define BOARD_HALL_LEAD           (2)

/* Stage3 current loop (Q15 gains ~ sealed CurKp/CurKi) */
#define BOARD_PI_ID_KP            ((int16_t)3000)   /* tighter Id for sine */
#define BOARD_PI_ID_KI            ((int16_t)120)
#define BOARD_PI_IQ_KP            ((int16_t)3000)
#define BOARD_PI_IQ_KI            ((int16_t)120)
#define BOARD_PI_KC               ((int16_t)32734)
#define BOARD_IL_PCT_MAX          ((uint16_t)52428) /* ~80% Us — need headroom @1.7k */
#define BOARD_IL_PCT_MIN          ((uint16_t)0)
#define BOARD_IQ_REF_DEFAULT      ((int16_t)350)    /* fixed-Iq sine tune */
#define BOARD_IQ_SIGN             (1)
/* Field weaken OFF for tune (set FW_ID_MAX>0 to re-enable) */
#define BOARD_FW_START_RPM        ((int16_t)2200)
#define BOARD_FW_ID_MAX           (0)      /* 0 = no Id weak (plain int: used in #if) */
#define BOARD_FW_RPM_SPAN         (1500)   /* plain int: used in #if */
#define BOARD_S3_KICK_MIN_MS      (250u)
#define BOARD_S3_KICK_MAX_MS      (1800u)
#define BOARD_S3_KICK_EDGES       (2u)
#define BOARD_S3_KICK_DUTY        (7u)
#define BOARD_S3_KICK_STEP_MS     (80u)
#define BOARD_S3_IQ_BOOST         ((int16_t)550)
#define BOARD_S3_BOOST_MS         (800u)
/*
 * I-f start:
 *  1) align: hold angle, Id current
 *  2) pull:  slow omega @ PULL_RPM until Hall sees motion
 *  3) accel: then ramp omega to handoff
 */
#define BOARD_S4_OL_ALIGN_MS      (600u)
#define BOARD_S4_OL_ALIGN_ID      ((int16_t)220)
#define BOARD_S4_OL_PULL_RPM      ((int16_t)50)
#define BOARD_S4_OL_PULL_IQ       ((int16_t)220)
#define BOARD_S4_OL_MOTION_RPM    ((int16_t)25)     /* filtered Hall rpm */
#define BOARD_S4_OL_MOTION_HOLD_MS (500u)
#define BOARD_S4_OL_DTH_RAMP_MS   (1500u)           /* short: I-f only to handoff */
#define BOARD_S4_OL_LEAD_RPM      ((int16_t)40)     /* unused in Hall I-f force ramp */
#define BOARD_S4_OL_SLEW_DIV      (20u)             /* faster I-f to handoff */
#define BOARD_S4_OL_IQ            ((int16_t)160)
#define BOARD_S4_OL_IQ_SIGN       (1)
#define BOARD_S4_OL_EXIT_RPM      ((int16_t)100)
#define BOARD_S4_OL_EXIT_EDGES    (4u)
#define BOARD_S5_FOC_WARM_PWM     (64u)
#define BOARD_S5_OCP_BLANK_MS     (80u)
#define BOARD_S5_LOCK_HOLD_MS     (300u)
#define BOARD_S5_OL_MIN_MS        (1000u)           /* allow earlier Hall lock */
#define BOARD_S5_SRPM_STABLE_MAX  ((int16_t)60)
/* 0=always I-f start. 1=Hall six-step kick if valid. */
#define BOARD_S5_KICK_IF_HALL     (0u)
/* SVM theta=0 is V+W- = s_vec[2], not s_vec[0]. q -= 120deg so FOC=6-step. */
#define BOARD_S3_SVM_Q_OFS        ((uint16_t)(65536u - 21845u))

/*
 * Speed loop: ref ramp + PI (signed, braking allowed) + Iq FF on drive side.
 * Braking channel: out_min=-BRAKE pulls overspeed back to ref.
 * 6-edge rpm average. REF_SLEW must match real accel (~317rpm/s @240iq):
 * too fast -> integrator parks at ceiling -> overshoot (CSV: 3330@3k).
 */
#define BOARD_SPD_PERIOD_MS       (10u)
#define BOARD_PI_SPD_KP           ((int16_t)10000)  /* ~30iq per 100rpm err */
#define BOARD_PI_SPD_KI           ((int16_t)500)    /* unwind -120->+120 in ~1s */
#define BOARD_SPD_DETUNE_RPM      ((int16_t)600)    /* below: speed PI gains /DIV */
#define BOARD_SPD_DETUNE_DIV      (2u)              /* /4 too soft: 200rpm droop->stall */
#define BOARD_SPD_REF_DEFAULT     ((int16_t)200)   /* mech rpm @ Pp=2 */
#define BOARD_SPD_REF_SLEW        ((int16_t)4)      /* rpm / 10ms = 400rpm/s */
#define BOARD_SPD_IQ_MAX          ((int16_t)320)    /* was 240: loaded cruise needs ~230 */
#define BOARD_SPD_IQ_BRAKE        ((int16_t)120)    /* max regen iq (<0) — under diagnosis */
#define BOARD_SPD_BRAKE_MIN_RPM   ((int16_t)500)    /* below: coast only, no regen brake */
#define BOARD_SPD_IQ_FF           ((int16_t)50)     /* iq ≈ FF*ref/3000 feedforward */
#define BOARD_SPD_IQ_IDLE         ((int16_t)0)      /* 0: no floor snap at err>=0 */
#define BOARD_SPD_IQ_HOLD         ((int16_t)12)
#define BOARD_SPD_IQ_START        ((int16_t)100)
#define BOARD_SPD_IQ_SLEW         ((int16_t)30)     /* iq / 10ms */
#define BOARD_SPD_EDGE_MIN_MS     (1u)

/* 0=E6S7/SSOP24 PA4 Udc; 1=QFN32 PA0 Udc + Hall PF1/PF0/PB9 */
#define BOARD_QFN32               (1)

#define BOARD_SYSCLK_HZ           (48000000u)
#define BOARD_PWM_TIM_MHZ         (48u)
/* 16k lim=3000 cycles — RAM exec + zero-div hot path made this possible */
#define BOARD_PWM_FREQ_KHZ        (16u)
#define BOARD_PWM_DEADTIME_US     (0.4f)
#define BOARD_PWM_ADC_TRG_DELTA   (10u)

#define BOARD_NVIC_PRIO_TIM1      (0u)
#define BOARD_NVIC_PRIO_ADC       (1u)

#define BOARD_ADC_INJ_LEN         (3u)
#if (BOARD_QFN32 != 0)
#define BOARD_ADC_CH_UDC          (ADC_Channel_2)
#else
#define BOARD_ADC_CH_UDC          (ADC_Channel_4)
#endif
#define BOARD_ADC_CH_IU           (ADC_Channel_OPA1)
#define BOARD_ADC_CH_IV           (ADC_Channel_OPA2)
#define BOARD_ADC_SAMPLETIME      (ADC_SampleTime_3_5Cycles)
#define BOARD_ADC_OFFSET_SAMPLES  (256u)
#define BOARD_ADC_FULL_CNT        (4095u)

#define BOARD_HW_VREF_V           (5.0f)
#define BOARD_HW_RSHUNT_OHM       (0.05f)
#define BOARD_HW_IGAIN            (10.0f)
#define BOARD_HW_DC_R1_KOHM       (10.0f)
#define BOARD_HW_DC_R2_KOHM       (2.0f)
#define BOARD_CUR_SIGN            (1)

/* Motor: confirmed pole_pairs = 2 */
#define BOARD_POLE_PAIRS          (2u)
#define BOARD_MOTOR_RS_OHM        (0.8f)
#define BOARD_MOTOR_LS_MH         (1.5f)

#define BOARD_S5_HANDOFF_RPM      ((int16_t)450)
/* I-f forced cmd; lock uses lower Hall threshold */
#define BOARD_S5_OL_CMD_RPM       ((int16_t)150)
#define BOARD_S5_OL_HANDOFF_RPM   ((int16_t)70)
#define BOARD_S5_OL_DROP_RPM      ((int16_t)30)
#define BOARD_S5_LOCK_MS          (200u)
#define BOARD_S5_OL_LOCK_MS       (100u)

#define BOARD_COMP_OCP_ENABLE     (1)
#define BOARD_COMP_OCP_FILT       (96u)
#define BOARD_COMP_OCP_VREF_N8    (1u)
#define BOARD_COMP_OCP_INP        (COMP2_InputPlus_PA1)

#define BOARD_UART_ENABLE         (1)
#define BOARD_UART_BAUD           (115200u)
#define BOARD_UART_PERIOD_MS      (50u)
#define BOARD_ISR_CYC_LIMIT \
  ((uint32_t)(BOARD_SYSCLK_HZ / ((uint32_t)BOARD_PWM_FREQ_KHZ * 1000u)))
#if (BOARD_QFN32 != 0)
#define BOARD_UART_GPIO           (GPIOB)
#define BOARD_UART_RCC            (RCC_AHB2Periph_GPIOB)
#define BOARD_UART_PIN            (GPIO_Pin_3)
#define BOARD_UART_PINSRC         (GPIO_PinSource3)
#define BOARD_UART_AF             (GPIO_AF_2)
#else
#define BOARD_UART_GPIO           (GPIOB)
#define BOARD_UART_RCC            (RCC_AHB2Periph_GPIOB)
#define BOARD_UART_PIN            (GPIO_Pin_6)
#define BOARD_UART_PINSRC         (GPIO_PinSource6)
#define BOARD_UART_AF             (GPIO_AF_0)
#endif

#define BOARD_HALL_ENABLE         (1)

/* ---- derived ---- */
#define BOARD_PWM_DEADTIME_US_X10 \
  ((uint16_t)((BOARD_PWM_DEADTIME_US) * 10.0f + 0.5f))
#define BOARD_PWM_PERIOD \
  ((uint16_t)((BOARD_PWM_TIM_MHZ * 500u) / BOARD_PWM_FREQ_KHZ))
#define BOARD_PWM_DEADTIME \
  ((uint16_t)((BOARD_PWM_DEADTIME_US_X10 * BOARD_PWM_TIM_MHZ) / 10u))

#define BOARD_COMP_N8_TO_INM(n)   ((uint32_t)(0x04u + ((n) - 1u)) << 2)
#define BOARD_COMP_OCP_INM        BOARD_COMP_N8_TO_INM(BOARD_COMP_OCP_VREF_N8)

#define BOARD_HW_I_MAX_A \
  (BOARD_HW_VREF_V * 0.5f / (BOARD_HW_IGAIN * BOARD_HW_RSHUNT_OHM))
#define BOARD_HW_UDC_KV \
  ((BOARD_HW_DC_R1_KOHM + BOARD_HW_DC_R2_KOHM) / BOARD_HW_DC_R2_KOHM)
#define BOARD_HW_UDC_MAX_V        (BOARD_HW_VREF_V * BOARD_HW_UDC_KV)
#define BOARD_UDC_RAW_TO_MV(raw) \
  ((uint32_t)(((uint32_t)(raw) * (uint32_t)((BOARD_HW_UDC_MAX_V) * 1000.0f + 0.5f)) / \
              (uint32_t)BOARD_ADC_FULL_CNT))

#endif /* __BOARD_CFG_H */
