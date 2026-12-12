#ifndef __BOARD_PWM_H
#define __BOARD_PWM_H

#include "ys32md220.h"
#include "board_cfg.h"

#ifdef __cplusplus
extern "C" {
#endif

void BoardPwm_Init(void);
void BoardPwm_MoeEnable(FunctionalState NewState);
void BoardPwm_SetCompareUVW(uint16_t ccr1, uint16_t ccr2, uint16_t ccr3);
void BoardPwm_SetTestMidDuty(void);
void BoardPwm_EnableAll(void);
void BoardPwm_BreakEnable(void);
void BoardPwm_BreakDisable(void);
void BoardPwm_BreakIRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* __BOARD_PWM_H */
