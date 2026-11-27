#ifndef __BOARD_COMP_H
#define __BOARD_COMP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void BoardComp_Init(void);
void BoardComp_OnTim1Break(void);
void BoardComp_ClearFault(void);
uint8_t BoardComp_GetOut(void);

#ifdef __cplusplus
}
#endif

#endif /* __BOARD_COMP_H */
