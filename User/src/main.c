/**
  ******************************************************************************
  * @file    main.c
  * @brief   HallFOC_MD220 — Hall sensored FOC (APP_STAGE=5).
  ******************************************************************************
  */
#include "ys32md220.h"
#include "main.h"
#include "board_cfg.h"
#include "board_ctx.h"
#include "board_pwm.h"
#include "board_adc.h"
#include "board_comp.h"
#include "board_hall.h"
#include "board_uart.h"
#include "board_isrtim.h"
#include "app_stage.h"

void RCC_Configuration(void)
{
  FLASH_SetLatency(FLASH_Latency_1);

  RCC_HSI_CLK(RCC_HSI_48M, RCC_HSI_CLK_Div1);
  RCC_HSICmd(ENABLE);
  while (RCC_GetFlagStatus(RCC_FLAG_HSIRDY) == RESET)
  {
  }

  RCC_SYSCLKConfig(RCC_SYSCLKSource_HSI);
  while (RCC_GetSYSCLKSource() != RCC_SYSCLKSource_HSI)
  {
  }

  FLASH_SetLatency(FLASH_Latency_1);
  RCC_HCLKConfig(RCC_SYSCLK_Div1);
  RCC_PCLKConfig(RCC_HCLK_Div1);
  SystemCoreClockUpdate();
  SystemCoreClock = BOARD_SYSCLK_HZ;
}

int main(void)
{

  RCC_Configuration();
  BoardCtx_Init();
  g_board.systick_ms = 0u;
  SysTick_Config(SystemCoreClock / 1000u);
  BoardUart_Init();
#if (BOARD_ISR_STATS_ENABLE != 0)
  BoardIsrTim_Init();
#endif
  BoardPwm_Init();
  BoardAdc_Init();
  BoardComp_Init();
  BoardPwm_BreakEnable();
  BoardHall_Init();
  AppStage_Init();

  while (1)
  {
    AppStage_Loop();
		
  }
}
