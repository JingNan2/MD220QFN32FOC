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

static void BoardPwm_ConfigTimeBase(void)
{
  TIM_TimeBaseInitTypeDef tb;

  tb.TIM_Prescaler = 0;
  tb.TIM_CounterMode = TIM_CounterMode_CenterAligned1;
  tb.TIM_Period = BOARD_PWM_PERIOD;
  tb.TIM_ClockDivision = 0;
  tb.TIM_RepetitionCounter = 0;
  TIM_TimeBaseInit(TIM1, &tb);
}

static void BoardPwm_ConfigOutputs(uint16_t pwm_zero, uint16_t adc_trg)
{
  TIM_OCInitTypeDef oc;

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
}

static void BoardPwm_ConfigBreak(void)
{
  TIM_BDTRInitTypeDef bdtr;

  bdtr.TIM_OSSRState = TIM_OSSRState_Disable;
  bdtr.TIM_OSSIState = TIM_OSSIState_Disable;
  bdtr.TIM_LOCKLevel = TIM_LOCKLevel_OFF;
  bdtr.TIM_DeadTime = BOARD_PWM_DEADTIME;
  bdtr.TIM_Break = TIM_Break_Disable;
  bdtr.TIM_BreakPolarity = TIM_BreakPolarity_High;
  bdtr.TIM_AutomaticOutput = TIM_AutomaticOutput_Disable;
  TIM_BDTRConfig(TIM1, &bdtr);
}

void BoardPwm_Init(void)
{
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

  BoardPwm_ConfigTimeBase();
  BoardPwm_ConfigOutputs(pwm_zero, adc_trg);
  TIM_SelectOutputTrigger(TIM1, TIM_TRGOSource_OC4Ref);
  BoardPwm_ConfigBreak();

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

  /* Arm the break input even while COMP2 is high: with BKE set the hardware
     forces MOE to 0 until the fault clears, which is the fail-safe state.
     TIM_BDTRConfig() rewrites BDTR and drops MOE, so this function must be
     called before BoardPwm_MoeEnable(), never after it. */
  TIM_BDTRStructInit(&bdtr);
  bdtr.TIM_OSSRState = TIM_OSSRState_Disable;
  bdtr.TIM_OSSIState = TIM_OSSIState_Disable;
  bdtr.TIM_LOCKLevel = TIM_LOCKLevel_OFF;
  bdtr.TIM_DeadTime = BOARD_PWM_DEADTIME;
  bdtr.TIM_Break = TIM_Break_Enable;
  bdtr.TIM_BreakPolarity = TIM_BreakPolarity_High;
  bdtr.TIM_AutomaticOutput = TIM_AutomaticOutput_Disable;
  TIM_BDTRConfig(TIM1, &bdtr);

  TIM_ClearFlag(TIM1, TIM_FLAG_Break);
  /* BKE stays armed regardless, so the comparator keeps MOE at 0. The IRQ is
     only enabled while COMP is low: BIF can re-assert as long as the break
     input is active, and the handler masks it until this point again. */
  if (BoardComp_GetOut() == 0u)
  {
    TIM_ITConfig(TIM1, TIM_IT_Break, ENABLE);
  }
  else
  {
    TIM_ITConfig(TIM1, TIM_IT_Break, DISABLE);
  }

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

void BoardPwm_MoeEnable(FunctionalState NewState)
{
  /* Never re-enable the bridge while an OCP is latched or the comparator is
     high right now. */
  if ((NewState != DISABLE) &&
      ((g_board.ocp_latched != 0u) || (BoardComp_GetOut() != 0u)))
  {
    NewState = DISABLE;
  }
  TIM_CtrlPWMOutputs(TIM1, NewState);
  /* The break input can veto MOE; keep the shadow equal to the real bit. */
  g_board.moe_on = ((TIM1->BDTR & TIM_BDTR_MOE) != 0u) ? 1u : 0u;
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

RAM_FN void BoardPwm_EnableAll(void)
{
  /* direct CCER write: runs every PWM tick via UsOutAB, keep it in SRAM */
  TIM1->CCER |= (uint16_t)(TIM_CCER_CC1E | TIM_CCER_CC1NE |
                           TIM_CCER_CC2E | TIM_CCER_CC2NE |
                           TIM_CCER_CC3E | TIM_CCER_CC3NE);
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
