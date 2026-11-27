/**
  ******************************************************************************
  * @file    board_isrtim.c
  * @brief   TIM14 free-run: PSC=0 ARR=0xFFFF, no IRQ. 1cnt=1 SYSCLK.
  ******************************************************************************
  */
#include "board_isrtim.h"
#include "ys32md220.h"

void BoardIsrTim_Init(void)
{
  TIM_TimeBaseInitTypeDef tb;

  RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM14, ENABLE);

  TIM_Cmd(TIM14, DISABLE);
  TIM_TimeBaseStructInit(&tb);
  tb.TIM_Prescaler = 0u;          /* 48MHz count */
  tb.TIM_Period = 0xFFFFu;        /* free wrap */
  tb.TIM_ClockDivision = TIM_CKD_DIV1;
  tb.TIM_CounterMode = TIM_CounterMode_Up;
  TIM_TimeBaseInit(TIM14, &tb);
  TIM_ITConfig(TIM14, TIM_IT_Update, DISABLE);
  TIM_SetCounter(TIM14, 0u);
  TIM_Cmd(TIM14, ENABLE);
}

__attribute__((section("RAMCODE1"))) uint16_t BoardIsrTim_Cnt(void)
{
  return (uint16_t)TIM14->CNT;
}

__attribute__((section("RAMCODE1"))) uint16_t BoardIsrTim_Delta(uint16_t t0, uint16_t t1)
{
  return (uint16_t)(t1 - t0); /* uint16 wrap OK for ISR << 1.3ms */
}
