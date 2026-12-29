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

#if (MOTOR_HALL_UART_ONLY != 0)
volatile int8_t hall_learn_result = 0; /* 0=学习中，1=保存成功，-1=保存失败。 */
#endif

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
#if (BOARD_ISR_STATS_ENABLE != 0)
  BoardIsrTim_Init();
#endif
  BoardPwm_Init();
#if (MOTOR_HALL_UART_ONLY != 0)
  /* 手转标定模式（仅此时使用串口打印）；正常 FOC 不初始化 UART、不占 PB3。 */
  BoardUart_Init();
  BoardHall_Init();
  {
    uint8_t last_state = 0xFFu;
    while (1)
    {
      if (g_board.ms_flag != 0u)
      {
        uint8_t state;
        int8_t learned;
        g_board.ms_flag = 0u;
        BoardHall_Poll();
        state = (uint8_t)((g_board.hall_u << 0) |
                          (g_board.hall_v << 1) |
                          (g_board.hall_w << 2));
        if (state != last_state)
        {
          last_state = state;
          BoardUart_PutChar((char)('0' + (state & 1u)));
          BoardUart_PutChar(',');
          BoardUart_PutChar((char)('0' + ((state >> 1) & 1u)));
          BoardUart_PutChar(',');
          BoardUart_PutChar((char)('0' + ((state >> 2) & 1u)));
          BoardUart_PutStr("\r\n");
        }
        learned = BoardHall_LearnPoll(state);
        if (learned != 0)
        {
          hall_learn_result = learned;
          if (learned > 0)
          {
            uint8_t step, hall;
            BoardUart_PutStr("HALL LEARN OK, CW sequence: ");
            for (step = 0u; step < 6u; step++)
            {
              for (hall = 1u; hall <= 6u; hall++)
              {
                if (BoardHall_GetStep(hall) == step)
                {
                  if (step != 0u) BoardUart_PutStr("->");
                  BoardUart_PutChar((char)('0' + hall));
                  break;
                }
              }
            }
            BoardUart_PutStr("\r\n");
          }
          else
          {
            BoardUart_PutStr("HALL LEARN SAVE FAILED\r\n");
          }
        }
      }
    }
  }
#else
  BoardAdc_Init();
  BoardComp_Init();
  BoardPwm_BreakEnable();
  BoardHall_Init();
  AppStage_Init();

  while (1)
  {
    AppStage_Loop();
  }
#endif
}
