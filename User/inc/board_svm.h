/**
  ******************************************************************************
  * @file    board_svm.h
  * @brief   Minimal SVPWM (UsOut) for Stage2+.
  ******************************************************************************
  */
#ifndef __BOARD_SVM_H
#define __BOARD_SVM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* duty 0..1 -> percent for BoardSvm_UsOut */
#define BOARD_DUTY_TO_PCT(d)   ((uint16_t)(((d) * 65536.0f) + 0.5f))
#define BOARD_PCT_FROM_PCTU8(p) ((uint16_t)(((uint32_t)(p) * 65536u) / 100u))

void BoardSvm_Init(void);
/* angle Q16 full circle; percent ~Q16 modulation */
void BoardSvm_UsOut(uint16_t percent, uint16_t angle);
/* pack: hi=sin Q15, lo=cos Q15 */
int32_t BoardSvm_CalSinCos(int16_t angle);

#ifdef __cplusplus
}
#endif

#endif
