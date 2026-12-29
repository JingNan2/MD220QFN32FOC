/**
  ******************************************************************************
  * @file    board_uart.c
  * @brief   Minimal UART1 TX driver, used ONLY by MOTOR_HALL_UART_ONLY hand-turn
  *          Hall learn mode. Normal FOC never initializes or calls UART1 (use
  *          jlinkscope over SWD instead). Unreferenced functions/strings are
  *          stripped by the linker in normal builds.
  ******************************************************************************
  */
#include "board_uart.h"
#include "board_cfg.h"
#include "ys32md220.h"

void BoardUart_Init(void)
{
  GPIO_InitTypeDef gpio;
  UART_InitTypeDef uart;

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
