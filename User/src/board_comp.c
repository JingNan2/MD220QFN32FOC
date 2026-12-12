/**
  ******************************************************************************
  * @file    board_comp.c
  * @brief   COMP2 OCP -> TIM1 Break (sealed PA1 / n/8 Vref).
  ******************************************************************************
  */
#include "board_comp.h"
#include "board_cfg.h"
#include "board_ctx.h"
#include "ys32md220.h"

#if (BOARD_COMP_OCP_ENABLE != 0)
static void BoardComp_ConfigComparator(void)
{
  GPIO_InitTypeDef gpio;
  COMP_InitTypeDef comp;
  uint32_t start_ms;

  RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_COMP1, ENABLE);
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_COMP2, ENABLE);
  RCC_AHB2PeriphClockCmd(RCC_AHB2Periph_GPIOA, ENABLE);

  VREFBUF_Cmd(ENABLE);

  gpio.GPIO_Mode = GPIO_Mode_AN;
  gpio.GPIO_Speed = GPIO_Speed_VeryHigh;
  gpio.GPIO_OType = GPIO_OType_PP;
  gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
  gpio.GPIO_Pin = GPIO_Pin_1;
  GPIO_Init(GPIOA, &gpio);

  COMP_DeInit(COMP2);
  COMP_StructInit(&comp);
  comp.COMP_PowerMode = COMP_PowerMode_High;
  comp.COMP_Polarity = COMP_Polarity_NotReversed;
  comp.COMP_FilterCount = BOARD_COMP_OCP_FILT;
  COMP_Init(COMP2, &comp);

  COMP2_InputPlusConfig(BOARD_COMP_OCP_INP);
  COMP2_InputMinusConfig(BOARD_COMP_OCP_INM);

  COMP_DigitalFilterCmd(COMP2, ENABLE);
  COMP12_InputHysteresisCmd(ENABLE);
  COMP_Cmd(COMP2, ENABLE);

  start_ms = g_board.systick_ms;
  while ((g_board.systick_ms - start_ms) < 2u)
  {
  }
  /* Route COMP2 to the TIM1 break input unconditionally: if the comparator
     is high at power-up we still want the bridge blocked, not an
     unprotected session with the break path never configured. */
  SYSCFG_COMPx_Break(SYSCFG_COMP2_BREAK_TIM1);
  COMP_LockCmd(COMP2, ENABLE);
}
#endif

void BoardComp_Init(void)
{
  g_board.ocp_break_count = 0u;
  g_board.ocp_latched = 0u;

#if (BOARD_COMP_OCP_ENABLE != 0)
  BoardComp_ConfigComparator();
#endif
}

void BoardComp_OnTim1Break(void)
{
#if (BOARD_COMP_OCP_ENABLE != 0)
  g_board.ocp_break_count++;
  g_board.ocp_latched = 1u;
  g_board.moe_on = 0u;
  TIM_CtrlPWMOutputs(TIM1, DISABLE);
  /* Mask the break IRQ: BIF may re-assert while COMP2 stays active. BKE is
     still armed, so the hardware keeps MOE at 0; BoardPwm_BreakEnable()
     re-enables the IRQ once the comparator is low again. */
  TIM_ITConfig(TIM1, TIM_IT_Break, DISABLE);
#endif
}

void BoardComp_ClearFault(void)
{
#if (BOARD_COMP_OCP_ENABLE != 0)
  if (COMP_GetOutStatus(COMP2) == RESET)
  {
    TIM_ClearFlag(TIM1, TIM_FLAG_Break);
    g_board.ocp_latched = 0u;
  }
#else
  g_board.ocp_latched = 0u;
#endif
}

uint8_t BoardComp_GetOut(void)
{
#if (BOARD_COMP_OCP_ENABLE != 0)
  return (uint8_t)((COMP_GetOutStatus(COMP2) == SET) ? 1u : 0u);
#else
  return 0u;
#endif
}
