/**
  ******************************************************************************
  * @file    board_qmath.h
  * @brief   Q-format helpers for Cortex-M0: reciprocal without HW divider.
  *          Called from app_stage.c (angle advance) and board_spd.c (rpm).
  ******************************************************************************
  */
#ifndef __BOARD_QMATH_H
#define __BOARD_QMATH_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Q20 reciprocal: returns round(1048576 / value), value in 1..65535.
   Two Newton steps; Q20 quantization < 0.1% for values <= 8000. */
uint32_t BoardQ_RecipQ20(uint16_t value);

#ifdef __cplusplus
}
#endif

#endif /* __BOARD_QMATH_H */
