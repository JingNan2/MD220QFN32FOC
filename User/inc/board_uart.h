#ifndef __BOARD_UART_H
#define __BOARD_UART_H

#ifdef __cplusplus
extern "C" {
#endif

/* Optional UART1 TX interface (PB3, 115200 8N1). Not called by FOC code. */
void BoardUart_Init(void);
void BoardUart_PutChar(char c);
void BoardUart_PutStr(const char *s);

#ifdef __cplusplus
}
#endif

#endif /* __BOARD_UART_H */
