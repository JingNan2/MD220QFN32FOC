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
/* Six-step: ph = 0 float / 1 PWM-high / 2 low (CCR=0); duty 1..ARR */
void BoardPwm_ApplySixStep(uint8_t ph_u, uint8_t ph_v, uint8_t ph_w, uint16_t duty);
void BoardPwm_AllFloat(void);
void BoardPwm_EnableAll(void);
/* Low-side only soft bootstrap; lo_pct = low FET on percent 1..99 */
void BoardPwm_BootstrapStart(uint8_t lo_pct);
void BoardPwm_BreakEnable(void);
void BoardPwm_BreakDisable(void);
void BoardPwm_BreakIRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* __BOARD_PWM_H */
