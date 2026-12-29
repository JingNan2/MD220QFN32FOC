#ifndef __BOARD_UART_H
#define __BOARD_UART_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Minimal TX helpers for MOTOR_HALL_UART_ONLY hand-turn learn mode only. */
void BoardUart_Init(void);
void BoardUart_PutChar(char c);
void BoardUart_PutStr(const char *s);

#ifdef __cplusplus
}
#endif

#endif /* __BOARD_UART_H */
