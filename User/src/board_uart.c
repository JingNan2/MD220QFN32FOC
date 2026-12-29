/**
  ******************************************************************************
  * @file    board_uart.c
  * @brief   UART1 TX interface kept for optional manual debugging only.
  *          Nothing in normal FOC calls these functions (jlinkscope over SWD
  *          is used instead), so the linker strips this module completely.
  *          Pin: PB3 (AF2), 115200 8N1.
  ******************************************************************************
  */
#include "board_uart.h"
#include "ys32md220.h"

void BoardUart_Init(void)
{
  GPIO_InitTypeDef gpio;
  UART_InitTypeDef uart;

  RCC_AHB2PeriphClockCmd(RCC_AHB2Periph_GPIOB, ENABLE);
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_UART1, ENABLE);

  gpio.GPIO_Pin = GPIO_Pin_3;
  gpio.GPIO_Mode = GPIO_Mode_AF;
  gpio.GPIO_Speed = GPIO_Speed_VeryHigh;
  gpio.GPIO_OType = GPIO_OType_PP;
  gpio.GPIO_PuPd = GPIO_PuPd_UP;
  GPIO_Init(GPIOB, &gpio);
  GPIO_PinAFConfig(GPIOB, GPIO_PinSource3, GPIO_AF_2);

  UART_StructInit(&uart);
  uart.UART_BaudRate = 115200u;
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
