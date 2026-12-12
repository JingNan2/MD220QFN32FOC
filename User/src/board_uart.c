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
#include "board_spd.h"
#include "app_stage.h"
#include "ys32md220.h"

#if (BOARD_UART_ENABLE != 0)

#if (BOARD_UART_PRINT_ENABLE != 0)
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

static void Uart_AppendComma(char *dst, uint8_t *length)
{
  if (*length < UART_NMAX)
  {
    dst[(*length)++] = ',';
  }
}

static void Uart_BuildMotionLine(char *dst, uint8_t *length)
{
  extern volatile uint8_t run_req;
  extern volatile int16_t spd_ref;

  /* ms,run,lock,hfb,iqref(applied),iqfb,id,uq,sref */
  Uart_FmtU32(dst, length, g_board.systick_ms);
  Uart_AppendComma(dst, length);
  Uart_FmtU32(dst, length, (uint32_t)run_req);
  Uart_AppendComma(dst, length);
  Uart_FmtU32(dst, length, (uint32_t)AppStage_GetLock());
  Uart_AppendComma(dst, length);
  Uart_FmtI32(dst, length, (int32_t)AppStage_GetSpdFb());
  Uart_AppendComma(dst, length);
  Uart_FmtI32(dst, length, (int32_t)g_il.iq_ref);
  Uart_AppendComma(dst, length);
  Uart_FmtI32(dst, length, (int32_t)g_il.iq);
  Uart_AppendComma(dst, length);
  Uart_FmtI32(dst, length, (int32_t)g_il.id);
  Uart_AppendComma(dst, length);
  Uart_FmtI32(dst, length, (int32_t)g_il.uq_q15);
  Uart_AppendComma(dst, length);
  Uart_FmtI32(dst, length, (int32_t)spd_ref);
  Uart_AppendComma(dst, length);
}

static void Uart_BuildDiagLine(char *dst, uint8_t *length)
{
  extern volatile uint8_t spd_en;
  extern volatile uint8_t soft_oc;
  extern volatile uint8_t stop_reason;
  extern volatile int16_t stop_ioc;
  extern volatile uint8_t stop_iph;

  /* ovf,cycm,hall,edge,ocnt,t14,jps,st,sen,moe,ocp,soc,sr,ioc,ph,flt,ffl */
  Uart_FmtU32(dst, length, (uint32_t)g_board.isr_ovf);
  Uart_AppendComma(dst, length);
  Uart_FmtU32(dst, length, (uint32_t)g_board.isr_cyc_max);
  Uart_AppendComma(dst, length);
  Uart_FmtU32(dst, length, (uint32_t)g_board.hall_valid);
  Uart_AppendComma(dst, length);
  Uart_FmtU32(dst, length, (uint32_t)g_spd.edge_period_ms);
  Uart_AppendComma(dst, length);
  Uart_FmtU32(dst, length, g_board.isr_ovf_cnt);
  Uart_AppendComma(dst, length);
  Uart_FmtU32(dst, length, (uint32_t)g_board.tim14_dms);
  Uart_AppendComma(dst, length);
  Uart_FmtU32(dst, length, (uint32_t)g_board.jeo_dms);
  Uart_AppendComma(dst, length);
  Uart_FmtU32(dst, length, (uint32_t)AppStage_GetState());
  Uart_AppendComma(dst, length);
  Uart_FmtU32(dst, length, (uint32_t)spd_en);
  Uart_AppendComma(dst, length);
  Uart_FmtU32(dst, length, (uint32_t)g_board.moe_on);
  Uart_AppendComma(dst, length);
  Uart_FmtU32(dst, length, (uint32_t)g_board.ocp_latched);
  Uart_AppendComma(dst, length);
  Uart_FmtU32(dst, length, (uint32_t)soft_oc);
  Uart_AppendComma(dst, length);
  Uart_FmtU32(dst, length, (uint32_t)stop_reason);
  Uart_AppendComma(dst, length);
  Uart_FmtI32(dst, length, (int32_t)stop_ioc);
  Uart_AppendComma(dst, length);
  Uart_FmtU32(dst, length, (uint32_t)stop_iph);
  Uart_AppendComma(dst, length);
  Uart_FmtU32(dst, length, (uint32_t)fault_code);
  Uart_AppendComma(dst, length);
  Uart_FmtU32(dst, length, (uint32_t)fault_flags);
  Uart_AppendComma(dst, length);
  Uart_FmtU32(dst, length, (uint32_t)AppStage_GetHallInvalid());
  Uart_AppendComma(dst, length);
  Uart_FmtU32(dst, length, (uint32_t)g_board.hall_state);
}

static void Uart_BuildLine(void)
{
  uint8_t length = 0u;

  Uart_BuildMotionLine(s_line, &length);
  Uart_BuildDiagLine(s_line, &length);
  if (length < (UART_NMAX - 1u))
  {
    s_line[length++] = '\r';
    s_line[length++] = '\n';
  }
  s_line_len = length;
  s_line_idx = 0u;
  s_busy = 1u;
}
#endif /* BOARD_UART_PRINT_ENABLE */

void BoardUart_Init(void)
{
  GPIO_InitTypeDef gpio;
  UART_InitTypeDef uart;

#if (BOARD_UART_PRINT_ENABLE != 0)
  s_last_ms = 0u;
  s_busy = 0u;
  s_line_len = 0u;
  s_line_idx = 0u;
#endif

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
  BoardUart_PutStr("\r\nms,run,lock,hfb,iqref,iqfb,id,uq,sref,ovf,cycm,hall,edge,ocnt,t14,jps,st,sen,moe,ocp,soc,sr,ioc,ph,flt,ffl,hinv,hst\r\n");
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
#if (BOARD_UART_PRINT_ENABLE == 0)
  return;
#else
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
#endif
}

#else

void BoardUart_Init(void) {}
void BoardUart_PutChar(char c) { (void)c; }
void BoardUart_PutStr(const char *s) { (void)s; }
void BoardUart_PutU32(uint32_t v) { (void)v; }
void BoardUart_PutI32(int32_t v) { (void)v; }
void BoardUart_Poll(void) {}

#endif
