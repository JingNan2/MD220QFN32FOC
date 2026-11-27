/**
  ******************************************************************************
  * @file    board_isrtim.h
  * @brief   Free-run TIM14 @ SYSCLK for ADC-ISR cycle measure.
  ******************************************************************************
  */
#ifndef __BOARD_ISRTIM_H
#define __BOARD_ISRTIM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void BoardIsrTim_Init(void);
uint16_t BoardIsrTim_Cnt(void);
uint16_t BoardIsrTim_Delta(uint16_t t0, uint16_t t1);

#ifdef __cplusplus
}
#endif

#endif
