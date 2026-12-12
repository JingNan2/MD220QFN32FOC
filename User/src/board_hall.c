/**
  ******************************************************************************
  * @file    board_hall.c
  * @brief   Hall GPIO + Gray-code validation (QFN32: HU=PF1 HV=PF0 HW=PB9).
  *          Valid one-bit edges pass immediately (no phase lag); 0/7 or
  *          non-adjacent states must persist for HALL_BAD_SAMPLES.
  ******************************************************************************
  */
#include "board_hall.h"
#include "board_cfg.h"
#include "board_ctx.h"
#include "ys32md220.h"

/* PWM tick (g_board.jeoseq_count) of the last accepted Hall edge. A Hall line
   can freeze at a legal state: no new edge arrives but hall_valid stays 1.
   app_stage uses this tick to detect that case. Defined outside the enable
   gate so the symbol always links. */
volatile uint32_t hall_last_edge_tick = 0u;

#if (BOARD_HALL_ENABLE != 0)

#define HALL_U_PIN   GPIO_Pin_1
#define HALL_U_PORT  GPIOF
#define HALL_V_PIN   GPIO_Pin_0
#define HALL_V_PORT  GPIOF
#define HALL_W_PIN   GPIO_Pin_9
#define HALL_W_PORT  GPIOB

#define HALL_BAD_SAMPLES  (3u)

/* Watch: raw Hall state and persistent Gray/sequence error counter. */
volatile uint8_t  hall_raw_state = 0u;
volatile uint16_t hall_seq_err_cnt = 0u;

static uint8_t s_bad_last = 0u;
static uint8_t s_bad_cnt = 0u;

static uint8_t Hall_IsAdjacent(uint8_t a, uint8_t b)
{
  uint8_t diff = (uint8_t)(a ^ b);

  return ((diff == 1u) || (diff == 2u) || (diff == 4u)) ? 1u : 0u;
}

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

  hall_last_edge_tick = g_board.jeoseq_count;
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
  hall_raw_state = st;

  /* atomic-ish raw snapshot for UART */
  g_board.hall_u = u;
  g_board.hall_v = v;
  g_board.hall_w = w;

  if (st == g_board.hall_state)
  {
    s_bad_cnt = 0u;
    return;
  }

  /* A valid one-bit neighbour is a real edge: accept immediately so the
     angle interpolation does not get extra phase lag at high speed. */
  if ((st >= 1u) && (st <= 6u) &&
      ((g_board.hall_state == 0u) ||
       (Hall_IsAdjacent(g_board.hall_state, st) != 0u)))
  {
    g_board.hall_state = st;
    g_board.hall_valid = 1u;
    hall_last_edge_tick = g_board.jeoseq_count;
    s_bad_cnt = 0u;
    return;
  }

  /* 0/7 or a non-adjacent jump: require HALL_BAD_SAMPLES in a row. */
  if (st == s_bad_last)
  {
    if (s_bad_cnt < 255u)
    {
      s_bad_cnt++;
    }
  }
  else
  {
    s_bad_last = st;
    s_bad_cnt = 1u;
  }
  if (s_bad_cnt < HALL_BAD_SAMPLES)
  {
    return;
  }

  hall_seq_err_cnt++;
  if ((st >= 1u) && (st <= 6u))
  {
    /* Persistent valid but non-adjacent: resync, keep closed loop. */
    g_board.hall_state = st;
    g_board.hall_valid = 1u;
    hall_last_edge_tick = g_board.jeoseq_count;
  }
  else
  {
    g_board.hall_valid = 0u;
  }
  s_bad_cnt = 0u;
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
