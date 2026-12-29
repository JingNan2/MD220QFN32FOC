#ifndef __BOARD_HALL_H
#define __BOARD_HALL_H

#include <stdint.h>
#include "board_cfg.h"

#ifdef __cplusplus
extern "C" {
#endif

void BoardHall_Init(void);
/* Read pins into g_board; call from 1ms or poll */
void BoardHall_Poll(void);
uint8_t BoardHall_GetStep(uint8_t state);
#if (MOTOR_HALL_UART_ONLY != 0)
/* 主循环手转学习：1=保存成功，-1=保存失败，0=未完成。 */
int8_t BoardHall_LearnPoll(uint8_t state);
#endif

/* g_board.jeoseq_count at the last accepted Hall edge (stale = frozen Hall). */
extern volatile uint32_t hall_last_edge_tick;

#ifdef __cplusplus
}
#endif

#endif /* __BOARD_HALL_H */
