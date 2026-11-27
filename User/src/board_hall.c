/**
  ******************************************************************************
  * @file    board_hall.c
  * @brief   Hall GPIO only (QFN32: HU=PF1 HV=PF0 HW=PB9). No angle/FOC.
  ******************************************************************************
  */
#include "board_hall.h"
#include "board_cfg.h"
#include "board_ctx.h"
#include "ys32md220.h"

#if (BOARD_HALL_ENABLE != 0)

#define HALL_U_PIN   GPIO_Pin_1
#define HALL_U_PORT  GPIOF
#define HALL_V_PIN   GPIO_Pin_0
#define HALL_V_PORT  GPIOF
#define HALL_W_PIN   GPIO_Pin_9
#define HALL_W_PORT  GPIOB

void BoardHall_Init(void)
{
  GPIO_InitTypeDef gpio;

  RCC_AHB2PeriphClockCmd(RCC_AHB2Periph_GPIOB, ENABLE);
  RCC_AHB2PeriphClockCmd(RCC_AHB2Periph_GPIOF, ENABLE);

  gpio.GPIO_Mode = GPIO_Mode_IN;
  gpio.GPIO_Speed = GPIO_Speed_VeryHigh;
  gpio.GPIO_OType = GPIO_OType_PP;
  gpio.GPIO_PuPd = GPIO_PuPd_UP;

  gpio.GPIO_Pin = HALL_U_PIN;
  GPIO_Init(HALL_U_PORT, &gpio);
  gpio.GPIO_Pin = HALL_V_PIN;
  GPIO_Init(HALL_V_PORT, &gpio);
  gpio.GPIO_Pin = HALL_W_PIN;
  GPIO_Init(HALL_W_PORT, &gpio);

  BoardHall_Poll();
}

RAM_FN void BoardHall_Poll(void)
{
  uint8_t u;
  uint8_t v;
  uint8_t w;
  uint8_t st;

  u = ((HALL_U_PORT->IDR & HALL_U_PIN) != 0u) ? 1u : 0u;
  v = ((HALL_V_PORT->IDR & HALL_V_PIN) != 0u) ? 1u : 0u;
  w = ((HALL_W_PORT->IDR & HALL_W_PIN) != 0u) ? 1u : 0u;
  st = (uint8_t)((u << 0) | (v << 1) | (w << 2));

  /* atomic-ish snapshot for UART */
  g_board.hall_u = u;
  g_board.hall_v = v;
  g_board.hall_w = w;
  g_board.hall_state = st;
  g_board.hall_valid = ((st >= 1u) && (st <= 6u)) ? 1u : 0u;
}

uint8_t BoardHall_GetState(void)
{
  return g_board.hall_state;
}

#else

void BoardHall_Init(void) {}
void BoardHall_Poll(void) {}
uint8_t BoardHall_GetState(void) { return 0u; }

#endif
