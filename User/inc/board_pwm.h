#ifndef __BOARD_PWM_H
#define __BOARD_PWM_H

#include "ys32md220.h"
#include "board_cfg.h"

#ifdef __cplusplus
extern "C" {
#endif

void BoardPwm_Init(void);
void BoardPwm_MoeEnable(FunctionalState NewState);
/* 直接内联到头文件：RAM 热代码与 Flash 调用者共用，避免单独占用 RAM 函数体或产生跨区跳转 */
static __forceinline void BoardPwm_SetCompareUVW(uint16_t ccr1, uint16_t ccr2, uint16_t ccr3)
{
  TIM1->CCR1 = (uint32_t)ccr1;
  TIM1->CCR2 = (uint32_t)ccr2;
  TIM1->CCR3 = (uint32_t)ccr3;
}
void BoardPwm_SetTestMidDuty(void);
static __forceinline void BoardPwm_EnableAll(void)
{
  TIM1->CCER |= (uint16_t)(TIM_CCER_CC1E | TIM_CCER_CC1NE |
                           TIM_CCER_CC2E | TIM_CCER_CC2NE |
                           TIM_CCER_CC3E | TIM_CCER_CC3NE);
}
void BoardPwm_BreakEnable(void);
void BoardPwm_BreakIRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* __BOARD_PWM_H */
