/**
  ******************************************************************************
  * @file    board_isrtim.h
  * @brief   Free-run TIM14 @ SYSCLK for ADC-ISR cycle measure.
  ******************************************************************************
  */
#ifndef __BOARD_ISRTIM_H
#define __BOARD_ISRTIM_H

#include <stdint.h>
#include "ys32md220.h"

#ifdef __cplusplus
extern "C" {
#endif

void BoardIsrTim_Init(void);
/* 纯读寄存器/16 位减法，内联到头文件避免占用 RAM 代码区 */
static __forceinline uint16_t BoardIsrTim_Cnt(void)
{
  return (uint16_t)TIM14->CNT;
}
static __forceinline uint16_t BoardIsrTim_Delta(uint16_t t0, uint16_t t1)
{
  return (uint16_t)(t1 - t0); /* uint16 自然回绕，适用于小于 1.3ms 的 ISR 间隔 */
}

#ifdef __cplusplus
}
#endif

#endif
