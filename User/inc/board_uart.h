#ifndef __BOARD_UART_H
#define __BOARD_UART_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void BoardUart_Init(void);
void BoardUart_PutChar(char c);
void BoardUart_PutStr(const char *s);
void BoardUart_PutU32(uint32_t v);
void BoardUart_PutI32(int32_t v);
/* Stage0 CSV poll */
void BoardUart_Poll(void);

#ifdef __cplusplus
}
#endif

#endif /* __BOARD_UART_H */
