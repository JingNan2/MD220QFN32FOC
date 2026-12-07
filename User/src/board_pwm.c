/**
  ******************************************************************************
  * @file    board_pwm.c
  * @brief   TIM1 6ch complementary PWM (HW only). MOE off by default.
  ******************************************************************************
  */
#include "board_pwm.h"
#include "board_comp.h"
#include "board_ctx.h"

static void BoardPwm_Gpio(void);

void BoardPwm_Init(void)
{
  TIM_TimeBaseInitTypeDef tb;
  TIM_OCInitTypeDef oc;
  TIM_BDTRInitTypeDef bdtr;
  uint16_t pwm_zero;
  uint16_t adc_trg;

  RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);
  RCC_AHB2PeriphClockCmd(RCC_AHB2Periph_GPIOA, ENABLE);

  TIM1->BDTR &= (uint16_t)(~TIM_BDTR_MOE);
  TIM1->CCER = 0u;
  TIM1->CR1 &= (uint16_t)(~TIM_CR1_CEN);

  BoardPwm_Gpio();

  pwm_zero = (uint16_t)(BOARD_PWM_PERIOD / 2u);
  adc_trg = (uint16_t)(BOARD_PWM_PERIOD - BOARD_PWM_ADC_TRG_DELTA);

  tb.TIM_Prescaler = 0;
  tb.TIM_CounterMode = TIM_CounterMode_CenterAligned1;
  tb.TIM_Period = BOARD_PWM_PERIOD;
  tb.TIM_ClockDivision = 0;
  tb.TIM_RepetitionCounter = 0;
  TIM_TimeBaseInit(TIM1, &tb);

  oc.TIM_OCMode = TIM_OCMode_PWM1;
  oc.TIM_OutputState = TIM_OutputState_Enable;
  oc.TIM_OutputNState = TIM_OutputNState_Enable;
  oc.TIM_Pulse = pwm_zero;
  oc.TIM_OCPolarity = TIM_OCPolarity_High;
  oc.TIM_OCNPolarity = TIM_OCNPolarity_High;
  oc.TIM_OCIdleState = TIM_OCIdleState_Reset;
  oc.TIM_OCNIdleState = TIM_OCNIdleState_Reset;

  TIM_OC1Init(TIM1, &oc);
  TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
  TIM_OC2Init(TIM1, &oc);
  TIM_OC2PreloadConfig(TIM1, TIM_OCPreload_Enable);
  TIM_OC3Init(TIM1, &oc);
  TIM_OC3PreloadConfig(TIM1, TIM_OCPreload_Enable);

  oc.TIM_OCMode = TIM_OCMode_PWM2;
  oc.TIM_Pulse = adc_trg;
  TIM_OC4Init(TIM1, &oc);
  TIM_OC4PreloadConfig(TIM1, TIM_OCPreload_Enable);

  TIM_OC1FastConfig(TIM1, TIM_OCFast_Enable);
  TIM_OC2FastConfig(TIM1, TIM_OCFast_Enable);
  TIM_OC3FastConfig(TIM1, TIM_OCFast_Enable);
  TIM_OC4FastConfig(TIM1, TIM_OCFast_Enable);

  TIM_SelectOutputTrigger(TIM1, TIM_TRGOSource_OC4Ref);

  bdtr.TIM_OSSRState = TIM_OSSRState_Disable;
  bdtr.TIM_OSSIState = TIM_OSSIState_Disable;
  bdtr.TIM_LOCKLevel = TIM_LOCKLevel_OFF;
  bdtr.TIM_DeadTime = BOARD_PWM_DEADTIME;
  bdtr.TIM_Break = TIM_Break_Disable;
  bdtr.TIM_BreakPolarity = TIM_BreakPolarity_High;
  bdtr.TIM_AutomaticOutput = TIM_AutomaticOutput_Disable;
  TIM_BDTRConfig(TIM1, &bdtr);

  TIM_ClearFlag(TIM1, TIM_FLAG_Break);
  TIM_ITConfig(TIM1, TIM_IT_Break, DISABLE);
  TIM_ITConfig(TIM1, TIM_IT_Update, DISABLE);

  TIM_Cmd(TIM1, ENABLE);
  TIM_CtrlPWMOutputs(TIM1, DISABLE);
  g_board.moe_on = 0u;
}

void BoardPwm_BreakEnable(void)
{
#if (BOARD_COMP_OCP_ENABLE != 0)
  NVIC_InitTypeDef nvic;
  TIM_BDTRInitTypeDef bdtr;
  uint16_t moe;

  if (BoardComp_GetOut() != 0u)
  {
    TIM_ITConfig(TIM1, TIM_IT_Break, DISABLE);
    TIM_ClearFlag(TIM1, TIM_FLAG_Break);
    return;
  }

  moe = (uint16_t)(TIM1->BDTR & TIM_BDTR_MOE);
  TIM_BDTRStructInit(&bdtr);
  bdtr.TIM_OSSRState = TIM_OSSRState_Disable;
  bdtr.TIM_OSSIState = TIM_OSSIState_Disable;
  bdtr.TIM_LOCKLevel = TIM_LOCKLevel_OFF;
  bdtr.TIM_DeadTime = BOARD_PWM_DEADTIME;
  bdtr.TIM_Break = TIM_Break_Enable;
  bdtr.TIM_BreakPolarity = TIM_BreakPolarity_High;
  bdtr.TIM_AutomaticOutput = TIM_AutomaticOutput_Disable;
  TIM_BDTRConfig(TIM1, &bdtr);
  if (moe != 0u)
  {
    TIM1->BDTR |= TIM_BDTR_MOE;
  }

  TIM_ClearFlag(TIM1, TIM_FLAG_Break);
  TIM_ITConfig(TIM1, TIM_IT_Break, ENABLE);

  nvic.NVIC_IRQChannel = TIM1_BRK_UP_TRG_COM_IRQn;
  nvic.NVIC_IRQChannelPriority = BOARD_NVIC_PRIO_TIM1;
  nvic.NVIC_IRQChannelCmd = ENABLE;
  NVIC_Init(&nvic);
#else
  TIM_ITConfig(TIM1, TIM_IT_Break, DISABLE);
  TIM_ClearFlag(TIM1, TIM_FLAG_Break);
#endif
}

void BoardPwm_BreakDisable(void)
{
  TIM_ITConfig(TIM1, TIM_IT_Break, DISABLE);
  TIM_ClearFlag(TIM1, TIM_FLAG_Break);
  TIM1->BDTR &= (uint16_t)(~TIM_BDTR_BKE);
}

void BoardPwm_BootstrapStart(uint8_t lo_pct)
{
  uint16_t ccr;
  uint8_t lo = lo_pct;

  if (lo < 1u)
  {
    lo = 1u;
  }
  if (lo > 90u)
  {
    lo = 90u; /* never hard 100% low (CCR=0) — trips OCP */
  }
  /* PWM1: OCx high when CNT<CCR; N-only => low FET on when OCx low */
  ccr = (uint16_t)(((uint32_t)BOARD_PWM_PERIOD * (uint32_t)(100u - lo)) / 100u);
  if (ccr < 1u)
  {
    ccr = 1u;
  }
  if (ccr >= BOARD_PWM_PERIOD)
  {
    ccr = (uint16_t)(BOARD_PWM_PERIOD - 1u);
  }
  BoardPwm_SetCompareUVW(ccr, ccr, ccr);
  /* CCxE off, CCxNE on (low-side only); keep CC4E for ADC TRGO */
  TIM1->CCER = (uint16_t)(TIM_CCER_CC1NE | TIM_CCER_CC2NE | TIM_CCER_CC3NE |
                           TIM_CCER_CC4E);
}

void BoardPwm_MoeEnable(FunctionalState NewState)
{
  TIM_CtrlPWMOutputs(TIM1, NewState);
  g_board.moe_on = (NewState != DISABLE) ? 1u : 0u;
}

RAM_FN void BoardPwm_SetCompareUVW(uint16_t ccr1, uint16_t ccr2, uint16_t ccr3)
{
  /* direct CCR writes: the lib call bounces through a veneer to Flash,
     ~10cyc x3 every PWM tick for nothing */
  TIM1->CCR1 = (uint32_t)ccr1;
  TIM1->CCR2 = (uint32_t)ccr2;
  TIM1->CCR3 = (uint32_t)ccr3;
}

void BoardPwm_SetTestMidDuty(void)
{
  uint16_t mid = (uint16_t)(BOARD_PWM_PERIOD / 2u);
  BoardPwm_SetCompareUVW(mid, mid, mid);
}

static void BoardPwm_ChEnable(uint8_t ch, uint8_t en)
{
  /* ch 1..3; en: both CCxE+CCxNE */
  uint16_t mask;
  if (ch == 1u)
  {
    mask = (uint16_t)(TIM_CCER_CC1E | TIM_CCER_CC1NE);
  }
  else if (ch == 2u)
  {
    mask = (uint16_t)(TIM_CCER_CC2E | TIM_CCER_CC2NE);
  }
  else
  {
    mask = (uint16_t)(TIM_CCER_CC3E | TIM_CCER_CC3NE);
  }
  if (en != 0u)
  {
    TIM1->CCER |= mask;
  }
  else
  {
    TIM1->CCER &= (uint16_t)(~mask);
  }
}

void BoardPwm_AllFloat(void)
{
  BoardPwm_ChEnable(1u, 0u);
  BoardPwm_ChEnable(2u, 0u);
  BoardPwm_ChEnable(3u, 0u);
}

RAM_FN void BoardPwm_EnableAll(void)
{
  /* inlined ChEnable x3: each call bounced through a veneer to Flash;
     this runs every PWM tick via UsOutAB */
  TIM1->CCER |= (uint16_t)(TIM_CCER_CC1E | TIM_CCER_CC1NE |
                           TIM_CCER_CC2E | TIM_CCER_CC2NE |
                           TIM_CCER_CC3E | TIM_CCER_CC3NE);
}

void BoardPwm_ApplySixStep(uint8_t ph_u, uint8_t ph_v, uint8_t ph_w, uint16_t duty)
{
  uint16_t ccr_u;
  uint16_t ccr_v;
  uint16_t ccr_w;
  uint16_t mid = (uint16_t)(BOARD_PWM_PERIOD / 2u);

  if (duty < 1u)
  {
    duty = 1u;
  }
  if (duty >= BOARD_PWM_PERIOD)
  {
    duty = (uint16_t)(BOARD_PWM_PERIOD - 1u);
  }

  /* 0=float (CCER off), 1=Hi PWM, 2=Lo CCR=0 */
  ccr_u = (ph_u == 1u) ? duty : ((ph_u == 2u) ? 0u : mid);
  ccr_v = (ph_v == 1u) ? duty : ((ph_v == 2u) ? 0u : mid);
  ccr_w = (ph_w == 1u) ? duty : ((ph_w == 2u) ? 0u : mid);
  BoardPwm_SetCompareUVW(ccr_u, ccr_v, ccr_w);

  BoardPwm_ChEnable(1u, (ph_u != 0u) ? 1u : 0u);
  BoardPwm_ChEnable(2u, (ph_v != 0u) ? 1u : 0u);
  BoardPwm_ChEnable(3u, (ph_w != 0u) ? 1u : 0u);
}

void BoardPwm_BreakIRQHandler(void)
{
  if ((TIM1->SR & TIM_SR_BIF) != 0u)
  {
    TIM1->SR = (uint16_t)(~TIM_SR_BIF);
    BoardComp_OnTim1Break();
  }
}

static void BoardPwm_Gpio(void)
{
  GPIO_InitTypeDef gpio;

  gpio.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_10 |
                  GPIO_Pin_11 | GPIO_Pin_12 | GPIO_Pin_15;
  gpio.GPIO_Mode = GPIO_Mode_AF;
  gpio.GPIO_Speed = GPIO_Speed_VeryHigh;
  gpio.GPIO_OType = GPIO_OType_PP;
  gpio.GPIO_PuPd = GPIO_PuPd_DOWN;
  GPIO_Init(GPIOA, &gpio);

  GPIO_PinAFConfig(GPIOA, GPIO_PinSource8, GPIO_AF_11);
  GPIO_PinAFConfig(GPIOA, GPIO_PinSource9, GPIO_AF_9);
  GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_9);
  GPIO_PinAFConfig(GPIOA, GPIO_PinSource11, GPIO_AF_8);
  GPIO_PinAFConfig(GPIOA, GPIO_PinSource12, GPIO_AF_8);
  GPIO_PinAFConfig(GPIOA, GPIO_PinSource15, GPIO_AF_4);
}
