/**
  ******************************************************************************
  * @file    board_uart.c
  * @brief   Non-blocking FOC short CSV (+ ovf)
  ******************************************************************************
  */
#include "board_uart.h"
#include "board_cfg.h"
#include "board_ctx.h"
#include "board_il.h"
#include "app_stage.h"
#include "ys32md220.h"

#if (BOARD_UART_ENABLE != 0)

static uint32_t s_last_ms;
static char s_line[128];
static uint8_t s_line_len;
static uint8_t s_line_idx;
static uint8_t s_busy;

#define UART_NMAX  (120u)

static void Uart_FmtU32(char *dst, uint8_t *n, uint32_t v)
{
  char tmp[10];
  uint8_t i = 0u;
  if (v == 0u)
  {
    if (*n < UART_NMAX)
    {
      dst[(*n)++] = '0';
    }
    return;
  }
  while (v > 0u)
  {
    tmp[i++] = (char)('0' + (v % 10u));
    v /= 10u;
  }
  while (i > 0u)
  {
    if (*n < UART_NMAX)
    {
      dst[(*n)++] = tmp[--i];
    }
    else
    {
      break;
    }
  }
}

static void Uart_FmtI32(char *dst, uint8_t *n, int32_t v)
{
  if (v < 0)
  {
    if (*n < UART_NMAX)
    {
      dst[(*n)++] = '-';
    }
    Uart_FmtU32(dst, n, (uint32_t)(-v));
  }
  else
  {
    Uart_FmtU32(dst, n, (uint32_t)v);
  }
}

static void Uart_BuildLine(void)
{
  uint8_t n = 0u;
  extern volatile uint8_t run_req;
  extern volatile int16_t iq_ref;
  extern volatile int16_t spd_ref;

  /* ms,run,lock,hfb,iqref,iqfb,id,uq,sref,ovf */
  Uart_FmtU32(s_line, &n, g_board.systick_ms);
  if (n < UART_NMAX) { s_line[n++] = ','; }
  Uart_FmtU32(s_line, &n, (uint32_t)run_req);
  if (n < UART_NMAX) { s_line[n++] = ','; }
  Uart_FmtU32(s_line, &n, (uint32_t)AppStage_GetLock());
  if (n < UART_NMAX) { s_line[n++] = ','; }
  Uart_FmtI32(s_line, &n, (int32_t)AppStage_GetSpdFb());
  if (n < UART_NMAX) { s_line[n++] = ','; }
  Uart_FmtI32(s_line, &n, (int32_t)iq_ref);
  if (n < UART_NMAX) { s_line[n++] = ','; }
  Uart_FmtI32(s_line, &n, (int32_t)g_il.iq);   /* measured q current */
  if (n < UART_NMAX) { s_line[n++] = ','; }
  Uart_FmtI32(s_line, &n, (int32_t)g_il.id);   /* measured d current (~0 healthy) */
  if (n < UART_NMAX) { s_line[n++] = ','; }
  Uart_FmtI32(s_line, &n, (int32_t)g_il.uq);   /* current-loop output */
  if (n < UART_NMAX) { s_line[n++] = ','; }
  Uart_FmtI32(s_line, &n, (int32_t)spd_ref);
  if (n < UART_NMAX) { s_line[n++] = ','; }
  Uart_FmtU32(s_line, &n, (uint32_t)g_board.isr_ovf);
  if (n < UART_NMAX) { s_line[n++] = ','; }
  Uart_FmtU32(s_line, &n, (uint32_t)g_board.isr_cyc_max);   /* worst tick, cycles */
  if (n < UART_NMAX) { s_line[n++] = ','; }
  Uart_FmtU32(s_line, &n, (uint32_t)g_board.isr_cyc_hall);  /* hall+angle section */
  if (n < UART_NMAX) { s_line[n++] = ','; }
  Uart_FmtU32(s_line, &n, (uint32_t)g_board.isr_cyc_il);    /* current-loop section */
  if (n < UART_NMAX) { s_line[n++] = ','; }
  Uart_FmtU32(s_line, &n, g_board.isr_ovf_cnt);             /* over-budget count */
  if (n < UART_NMAX) { s_line[n++] = ','; }
  Uart_FmtU32(s_line, &n, (uint32_t)g_board.tim14_dms);     /* TIM14 cnt/ms: 48000=48MHz */
  if (n < UART_NMAX) { s_line[n++] = ','; }
  Uart_FmtU32(s_line, &n, (uint32_t)g_board.jeo_dms);       /* jeoseq/ms: expect 8 */
  if (n < (UART_NMAX - 1u))
  {
    s_line[n++] = '\r';
    s_line[n++] = '\n';
  }
  s_line_len = n;
  s_line_idx = 0u;
  s_busy = 1u;
}

void BoardUart_Init(void)
{
  GPIO_InitTypeDef gpio;
  UART_InitTypeDef uart;

  s_last_ms = 0u;
  s_busy = 0u;
  s_line_len = 0u;
  s_line_idx = 0u;

  RCC_AHB2PeriphClockCmd(BOARD_UART_RCC, ENABLE);
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_UART1, ENABLE);

  gpio.GPIO_Pin = BOARD_UART_PIN;
  gpio.GPIO_Mode = GPIO_Mode_AF;
  gpio.GPIO_Speed = GPIO_Speed_VeryHigh;
  gpio.GPIO_OType = GPIO_OType_PP;
  gpio.GPIO_PuPd = GPIO_PuPd_UP;
  GPIO_Init(BOARD_UART_GPIO, &gpio);
  GPIO_PinAFConfig(BOARD_UART_GPIO, BOARD_UART_PINSRC, BOARD_UART_AF);

  UART_StructInit(&uart);
  uart.UART_BaudRate = BOARD_UART_BAUD;
  uart.UART_WordLength = UART_WordLength_8b;
  uart.UART_StopBits = UART_StopBits_1;
  uart.UART_Parity = UART_Parity_No;
  uart.UART_Mode = UART_Mode_Tx;
  uart.UART_HardwareFlowControl = UART_HardwareFlowControl_None;
  UART_Init(UART1, &uart);
  UART_Cmd(UART1, ENABLE);

  BoardUart_PutStr("\r\nHallFOC STAGE");
  BoardUart_PutU32((uint32_t)APP_STAGE);
  BoardUart_PutStr("\r\nms,run,lock,hfb,iqref,iqfb,id,uq,sref,ovf,cycm,hmax,ilmax,ocnt,t14,jps\r\n");
}

void BoardUart_PutChar(char c)
{
  uint32_t guard = 0u;
  while (UART_GetFlagStatus(UART1, UART_FLAG_TXE) == RESET)
  {
    if (++guard > 100000u)
    {
      return;
    }
  }
  UART_SendData(UART1, (uint16_t)c);
}

void BoardUart_PutStr(const char *s)
{
  while ((s != 0) && (*s != 0))
  {
    BoardUart_PutChar(*s++);
  }
}

void BoardUart_PutU32(uint32_t v)
{
  char buf[10];
  uint8_t i = 0u;
  if (v == 0u)
  {
    BoardUart_PutChar('0');
    return;
  }
  while (v > 0u)
  {
    buf[i++] = (char)('0' + (v % 10u));
    v /= 10u;
  }
  while (i > 0u)
  {
    BoardUart_PutChar(buf[--i]);
  }
}

void BoardUart_PutI32(int32_t v)
{
  if (v < 0)
  {
    BoardUart_PutChar('-');
    BoardUart_PutU32((uint32_t)(-v));
  }
  else
  {
    BoardUart_PutU32((uint32_t)v);
  }
}

void BoardUart_Poll(void)
{
  uint32_t now = g_board.systick_ms;

  if (s_busy != 0u)
  {
    if (UART_GetFlagStatus(UART1, UART_FLAG_TXE) != RESET)
    {
      if (s_line_idx < s_line_len)
      {
        UART_SendData(UART1, (uint16_t)s_line[s_line_idx++]);
      }
      else
      {
        s_busy = 0u;
      }
    }
    return;
  }

  if ((now - s_last_ms) < (uint32_t)BOARD_UART_PERIOD_MS)
  {
    return;
  }
  s_last_ms = now;
  Uart_BuildLine();
}

#else

void BoardUart_Init(void) {}
void BoardUart_PutChar(char c) { (void)c; }
void BoardUart_PutStr(const char *s) { (void)s; }
void BoardUart_PutU32(uint32_t v) { (void)v; }
void BoardUart_PutI32(int32_t v) { (void)v; }
void BoardUart_Poll(void) {}

#endif
