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

/* 供 ISR 边沿冷路径内联使用：与 BoardQ_RecipQ20 同一实现，避免 BL 与栈帧溢出 */
static __forceinline uint32_t BoardQ_RecipQ20Fast(uint16_t value)
{
  static const uint16_t seed_q14[8] = {
    30841u, 27588u, 24966u, 22795u, 20971u, 19418u, 18077u, 16912u
  };
  uint32_t normalized = value;
  uint16_t x_q15;
  uint16_t y_q14;
  uint32_t shift = 0u;
  uint32_t index;
  int32_t product;

  if (value == 0u)
  {
    return 0xFFFFFFFFu;
  }
  /* 用 uint32_t 归一化移位，省掉每次 uint16_t 截断产生的多余移位对 */
  if ((normalized & 0xFF00u) == 0u) { normalized <<= 8; shift += 8u; }
  if ((normalized & 0xF000u) == 0u) { normalized <<= 4; shift += 4u; }
  if ((normalized & 0xC000u) == 0u) { normalized <<= 2; shift += 2u; }
  if ((normalized & 0x8000u) == 0u) { normalized <<= 1; shift += 1u; }

  x_q15 = (uint16_t)(normalized >> 1);
  index = (normalized >> 12) - 8u;
  y_q14 = seed_q14[index];

  product = ((int32_t)x_q15 * (int32_t)y_q14) >> 15;
  y_q14 = (uint16_t)(((int32_t)y_q14 * (int32_t)(32768 - product)) >> 14);
  product = ((int32_t)x_q15 * (int32_t)y_q14) >> 15;
  y_q14 = (uint16_t)(((int32_t)y_q14 * (int32_t)(32768 - product)) >> 14);

  return (((uint32_t)y_q14 << shift) + 0x200u) >> 10;
}

#ifdef __cplusplus
}
#endif

#endif /* __BOARD_QMATH_H */
