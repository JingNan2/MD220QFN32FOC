/**
  ******************************************************************************
  * @file    ys32md220_it.c
  * @brief   IRQ: SysTick / TIM1 Break / ADC JEOSEQ
  ******************************************************************************
  */
#include "main.h"
#include "ys32md220_it.h"
#include "board_ctx.h"
#include "board_pwm.h"
#include "board_adc.h"
#include "board_fg.h"

void NMI_Handler(void)
{
}

void HardFault_Handler(void)
{
  while (1)
  {
  }
}

void SVC_Handler(void)
{
}

void PendSV_Handler(void)
{
}

void SysTick_Handler(void)
{
  g_board.systick_ms++;
  g_board.ms_flag = 1u;
}

void TIM1_BRK_UP_TRG_COM_IRQHandler(void)
{
  BoardPwm_BreakIRQHandler();
}

void ADC_COMP_IRQHandler(void)
{
  BoardAdc_IRQHandler();
}

void TIM3_IRQHandler(void)
{
  BoardFg_Tim3IRQHandler();
}
