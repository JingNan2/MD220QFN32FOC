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

void BoardSvm_Init(void);
/* ualpha_q15/ubeta_q15: ud/uq units, full scale = BOARD_IL_PCT_MAX/2 */
void BoardSvm_UsOutAB(int16_t ualpha_q15, int16_t ubeta_q15);
/* pack: hi=sin Q15, lo=cos Q15 */
int32_t BoardSvm_CalSinCos(int16_t angle);

#ifdef __cplusplus
}
#endif

#endif
