/**
  ******************************************************************************
  * @file    board_fg.c
  * @brief   FG tachometer pulse output on PB3 (UART1 TX pin, QFN32 pin 26).
  *
  * Hardware path on board: PB3 (FG_mcu) -> R26 (1kΩ) -> XH-4PWB J1 pin 4 (FG).
  * Two modes selected by MOTOR_FG_POS_LOCK_EN (mapped to BOARD_FG_POS_LOCK_EN):
  *
  *   1 = Position-locked FG (default): FG phase accumulates directly from the FOC
  *       electrical angle delta every PWM tick (BOARD_PWM_FREQ_KHZ), so every mechanical
  *       revolution produces exactly MOTOR_FG_PPR pulses with zero cumulative
  *       drift, and the FG edge phase relative to phase current stays fixed.
  *       FG phase 0 (rising edge) aligns to electrical angle MOTOR_FG_PHASE_DEG10.
  *       When MOE is off (coasting), phase is integrated from measured hall rpm.
  *       Called from BoardFg_OnPwmAngle() inside ADC ISR (Flash code).
  *
  *   0 = Free-running timer FG: TIM3 update ISR toggles PB3 with 50% duty from
  *       filtered speed_fb_rpm (updated every 5 ms). f = rpm_abs * PPR / 60.
  ******************************************************************************
  */
#include "board_fg.h"
#include "board_cfg.h"
#include "board_ctx.h"
#include "board_spd.h"
#include "ys32md220.h"

#define FG_PORT         GPIOB
#define FG_PIN          GPIO_Pin_3

/* 滑行测速积分的相位步进比例：每拍电角度增量 Q16 = rpm*PPR*65536/(60*f_pwm)。
 * 令 f_pwm = BOARD_PWM_FREQ_KHZ*1000 Hz，化简得 65536/(60000*BOARD_PWM_FREQ_KHZ)
 *           = 2048/(1875*BOARD_PWM_FREQ_KHZ)，分子分母均为编译期整数。
 * 16kHz 时 2048/30000 与原 1024/15000 完全等价，修改载波频率无需再改本文件。 */
#define FG_COAST_NUM    (2048)
#define FG_COAST_DEN    (1875 * (int32_t)BOARD_PWM_FREQ_KHZ)

volatile uint32_t fg_freq_hz = 0u;
volatile uint32_t fg_pulses = 0u;
volatile uint16_t fg_half_ticks = 0u;
volatile uint16_t fg_psc = 0u;

#if (BOARD_FG_POS_LOCK_EN == 0)
static uint8_t s_fg_running = 0u;

static void Fg_StopAndIdleHigh(void)
{
  TIM_Cmd(TIM3, DISABLE);
  TIM3->SR &= ~(uint32_t)TIM_FLAG_Update;
  FG_PORT->BSRR = (uint32_t)FG_PIN;   /* BSRR low 16 = set high */
  s_fg_running = 0u;
  fg_freq_hz = 0u;
  fg_half_ticks = 0u;
}
#endif

#if (BOARD_FG_POS_LOCK_EN == 0)
/* Prescalers give 1MHz, 100kHz, 10kHz tick when SYSCLK = 48MHz */
static const uint16_t s_fg_psc_tbl[3] = {
  (uint16_t)((BOARD_SYSCLK_HZ / 1000000u) - 1u),
  (uint16_t)((BOARD_SYSCLK_HZ / 100000u) - 1u),
  (uint16_t)((BOARD_SYSCLK_HZ / 10000u) - 1u)
};

/* half_ticks = s_fg_num_tbl[r] / (rpm_abs * PPR), half_ticks = f_tim*30/(rpm*PPR) */
static const uint32_t s_fg_num_tbl[3] = {
  (BOARD_SYSCLK_HZ * 30u) / (BOARD_SYSCLK_HZ / 1000000u),
  (BOARD_SYSCLK_HZ * 30u) / (BOARD_SYSCLK_HZ / 100000u),
  (BOARD_SYSCLK_HZ * 30u) / (BOARD_SYSCLK_HZ / 10000u)
};
static uint8_t s_fg_range = 0u;
static uint8_t s_fg_ms_cnt = 0u;
#else
/* Compact position-locked state (9 bytes total, tight RW_IRAM1 budget).
 * s_fg_state: bit7 = running flag, bits 0..6 = 1 ms divider count.
 * s_fg_phase Q16: [0, 0x8000) high, [0x8000, 0x10000) low -> 50% duty,
 * rising edge at wrap 0xFFFF -> 0x0000. s_fg_rem is shared exact remainder. */
static int32_t  s_fg_rem = 0;
static uint16_t s_fg_prev_ang = 0u;
static uint16_t s_fg_phase = 0u;
static uint8_t  s_fg_state = 0u;

#define FG_RUN_FLAG       (0x80u)
#define FG_MS_MASK        (0x7Fu)
#define FG_IS_RUNNING()   ((s_fg_state & FG_RUN_FLAG) != 0u)

static void Fg_StopAndIdleHigh(void)
{
  FG_PORT->BSRR = (uint32_t)FG_PIN;   /* BSRR low 16 = set high */
  s_fg_state &= FG_MS_MASK;
  fg_freq_hz = 0u;
}

static void Fg_ApplyPhaseLevel(uint16_t ph)
{
  uint8_t high = (ph < 0x8000u) ? 1u : 0u;
  uint8_t cur_high = ((FG_PORT->ODR & FG_PIN) != 0u) ? 1u : 0u;

  if (high != cur_high)
  {
    if (high != 0u)
    {
      FG_PORT->BSRR = (uint32_t)FG_PIN;
      fg_pulses++;
    }
    else
    {
      FG_PORT->BSRR = ((uint32_t)FG_PIN << 16);
    }
  }
}
#endif

void BoardFg_Init(void)
{
  GPIO_InitTypeDef gpio;

#if (BOARD_FG_EN == 0)
  /* FG disabled: release PB3 as a harmless pull-up input so UART/debug pads are free */
  RCC_AHB2PeriphClockCmd(RCC_AHB2Periph_GPIOB, ENABLE);
  GPIO_StructInit(&gpio);
  gpio.GPIO_Pin = FG_PIN;
  gpio.GPIO_Mode = GPIO_Mode_IN;
  gpio.GPIO_PuPd = GPIO_PuPd_UP;
  GPIO_Init(FG_PORT, &gpio);
  return;
#else
  RCC_AHB2PeriphClockCmd(RCC_AHB2Periph_GPIOB, ENABLE);

  /* Preload ODR high before switching pin to output to avoid low glitch */
  FG_PORT->BSRR = (uint32_t)FG_PIN;
  GPIO_StructInit(&gpio);
  gpio.GPIO_Pin = FG_PIN;
  gpio.GPIO_Mode = GPIO_Mode_OUT;
  gpio.GPIO_Speed = GPIO_Speed_Low;
  gpio.GPIO_OType = (BOARD_FG_OPEN_DRAIN != 0) ? GPIO_OType_OD : GPIO_OType_PP;
  gpio.GPIO_PuPd = GPIO_PuPd_UP;
  GPIO_Init(FG_PORT, &gpio);

#if (BOARD_FG_POS_LOCK_EN == 0)
  s_fg_running = 0u;
#endif
  fg_freq_hz = 0u;
  fg_pulses = 0u;
  fg_half_ticks = 0u;
  fg_psc = 0u;

#if (BOARD_FG_POS_LOCK_EN == 0)
  {
    TIM_TimeBaseInitTypeDef tb;
    NVIC_InitTypeDef nvic;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    TIM_TimeBaseStructInit(&tb);
    tb.TIM_Prescaler = s_fg_psc_tbl[0];
    tb.TIM_CounterMode = TIM_CounterMode_Up;
    tb.TIM_Period = 65535u;
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM3, &tb);
    TIM_ARRPreloadConfig(TIM3, ENABLE);
    TIM_SetCounter(TIM3, 0u);
    TIM_ClearFlag(TIM3, TIM_FLAG_Update);
    TIM_ITConfig(TIM3, TIM_IT_Update, ENABLE);
    /* Timer stays disabled until speed >= MOTOR_FG_MIN_RPM */

    nvic.NVIC_IRQChannel = TIM3_IRQn;
    nvic.NVIC_IRQChannelPriority = BOARD_NVIC_PRIO_FG;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    s_fg_range = 0u;
    s_fg_ms_cnt = 0u;
    fg_psc = s_fg_psc_tbl[0];
  }
#else
  s_fg_rem = 0;
  s_fg_prev_ang = 0u;
  s_fg_phase = 0u;
  s_fg_state = 0u;
#endif
#endif
}

void BoardFg_Tim3IRQHandler(void)
{
#if (BOARD_FG_EN == 1) && (BOARD_FG_POS_LOCK_EN == 0)
  if ((TIM3->SR & (uint32_t)TIM_FLAG_Update) != 0u)
  {
    TIM3->SR &= ~(uint32_t)TIM_FLAG_Update;
    if ((FG_PORT->ODR & FG_PIN) != 0u)
    {
      FG_PORT->BSRR = ((uint32_t)FG_PIN << 16);
    }
    else
    {
      FG_PORT->BSRR = FG_PIN;
      fg_pulses++;
    }
  }
#endif
}

#if (BOARD_FG_POS_LOCK_EN != 0)
/* Runs at PWM/ADC rate (BOARD_PWM_FREQ_KHZ kHz), called from BoardAdc_IRQHandler right before
 * Snap_IsrTick(). angle_q16 is the FOC electrical angle of this PWM cycle. */
void BoardFg_OnPwmAngle(uint16_t angle_q16)
{
#if (BOARD_FG_EN == 1)
  int32_t rpm = (int32_t)g_spd.speed_fb_rpm;
  int32_t rpm_abs = (rpm < 0) ? -rpm : rpm;
  int32_t inc;

  if (rpm_abs < (int32_t)BOARD_FG_MIN_RPM)
  {
    if (FG_IS_RUNNING())
    {
      Fg_StopAndIdleHigh();
    }
    s_fg_prev_ang = angle_q16;
    return;
  }

  if (!FG_IS_RUNNING())
  {
    /* Align phase=0 (rising edge) to electrical angle BOARD_FG_PHASE_Q16. */
    int32_t rel_ang = (int32_t)(int16_t)(angle_q16 - BOARD_FG_PHASE_Q16);
    int32_t v0 = rel_ang * (int32_t)BOARD_FG_PPR;
    int32_t ph0 = v0 / (int32_t)BOARD_POLE_PAIRS;
    s_fg_phase = (uint16_t)ph0;
    s_fg_rem = v0 - ph0 * (int32_t)BOARD_POLE_PAIRS;
    s_fg_state = FG_RUN_FLAG;
    Fg_ApplyPhaseLevel(s_fg_phase);
  }

  if (g_board.moe_on != 0u)
  {
    /* Driven: advance FG phase with actual FOC electrical angle delta */
    int32_t dth = (int32_t)(int16_t)(angle_q16 - s_fg_prev_ang);
    int32_t v = s_fg_rem + dth * (int32_t)BOARD_FG_PPR;
    inc = v / (int32_t)BOARD_POLE_PAIRS;
    s_fg_rem = v - inc * (int32_t)BOARD_POLE_PAIRS;
  }
  else
  {
    /* 滑行（MOE 关闭、角度冻结）：按测速积分 FG 相位，比例随 BOARD_PWM_FREQ_KHZ 自动同步 */
    int32_t v = s_fg_rem + rpm * (int32_t)BOARD_FG_PPR * FG_COAST_NUM;
    inc = v / FG_COAST_DEN;
    s_fg_rem = v - inc * FG_COAST_DEN;
  }
  s_fg_prev_ang = angle_q16;

  s_fg_phase = (uint16_t)((int32_t)s_fg_phase + inc);
  Fg_ApplyPhaseLevel(s_fg_phase);
#endif
}
#endif

void BoardFg_On1ms(void)
{
#if (BOARD_FG_EN == 1)
#if (BOARD_FG_POS_LOCK_EN != 0)
  /* Debug frequency readout from rpm (actual waveform follows phase accumulator) */
  uint8_t ms = (uint8_t)((s_fg_state & FG_MS_MASK) + 1u);
  if (ms >= 5u)
  {
    uint32_t rpm_abs = (uint32_t)g_spd.speed_fb_rpm;
    ms = 0u;
    if ((int32_t)rpm_abs < 0)
    {
      rpm_abs = (uint32_t)(-(int32_t)rpm_abs);
    }
    if (FG_IS_RUNNING())
    {
      fg_freq_hz = (rpm_abs * (uint32_t)BOARD_FG_PPR) / 60u;
    }
  }
  s_fg_state = (uint8_t)((s_fg_state & FG_RUN_FLAG) | (ms & FG_MS_MASK));
#else
  int32_t rpm = (int32_t)g_spd.speed_fb_rpm;
  uint32_t rpm_abs;
  uint32_t denom;
  uint32_t ticks;
  uint8_t r;

  s_fg_ms_cnt++;
  if (s_fg_ms_cnt < 5u)
  {
    return;
  }
  s_fg_ms_cnt = 0u;

  if (rpm < 0)
  {
    rpm = -rpm;
  }
  rpm_abs = (uint32_t)rpm;
  if (rpm_abs < (uint32_t)BOARD_FG_MIN_RPM)
  {
    if (s_fg_running != 0u)
    {
      Fg_StopAndIdleHigh();
    }
    return;
  }

  denom = rpm_abs * (uint32_t)BOARD_FG_PPR;
  r = s_fg_range;
  ticks = s_fg_num_tbl[r] / denom;

  /* Hysteresis 6400 vs 64000 (10x apart) prevents PSC boundary chatter */
  if ((ticks < 6400u) && (r > 0u))
  {
    r--;
    ticks = s_fg_num_tbl[r] / denom;
  }
  else if (ticks > 64000u)
  {
    if ((r < 1u) && (ticks > 64000u))
    {
      r = 1u;
      ticks = s_fg_num_tbl[r] / denom;
    }
    if ((r < 2u) && (ticks > 64000u))
    {
      r = 2u;
      ticks = s_fg_num_tbl[r] / denom;
    }
    if (ticks > 65000u)
    {
      ticks = 65000u;
    }
  }

  if ((s_fg_running == 0u) || (r != s_fg_range))
  {
    /* PSC and first ARR must be latched by an update event before enabling */
    TIM_Cmd(TIM3, DISABLE);
    TIM3->PSC = s_fg_psc_tbl[r];
    TIM3->ARR = (uint16_t)(ticks - 1u);
    TIM3->CNT = 0u;
    TIM_GenerateEvent(TIM3, TIM_EventSource_Update);
    TIM3->SR &= ~(uint32_t)TIM_FLAG_Update;
    FG_PORT->BSRR = (uint32_t)FG_PIN;   /* idle high at start of each half period */
    s_fg_range = r;
    s_fg_running = 1u;
    fg_psc = s_fg_psc_tbl[r];
    TIM_Cmd(TIM3, ENABLE);
  }
  else
  {
    /* ARR is preloaded (ARPE=1): applies cleanly at next half-cycle boundary */
    TIM3->ARR = (uint16_t)(ticks - 1u);
  }

  fg_half_ticks = (uint16_t)ticks;
  fg_freq_hz = denom / 60u;
#endif
#endif
}
