#ifndef __BOARD_HALL_H
#define __BOARD_HALL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void BoardHall_Init(void);
/* Read pins into g_board; call from 1ms or poll */
void BoardHall_Poll(void);
uint8_t BoardHall_GetState(void);

/* g_board.jeoseq_count at the last accepted Hall edge (stale = frozen Hall). */
extern volatile uint32_t hall_last_edge_tick;

#ifdef __cplusplus
}
#endif

#endif /* __BOARD_HALL_H */
