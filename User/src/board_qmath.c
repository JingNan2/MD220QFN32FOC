/**
  ******************************************************************************
  * @file    board_qmath.c
  * @brief   Q20 reciprocal for Cortex-M0 (MUL + shift, no HW divider).
  *          Called from app_stage.c and board_spd.c only.
  ******************************************************************************
  */
#include "board_qmath.h"

/* Seed = round(16384 / X) in Q14, X = (8.5 + i) / 16, i = 0..7.
   Worst seed error ~6%; two Newton steps leave only Q20 quantization. */
static const uint16_t s_recip_seed_q14[8] = {
  30841u, 27588u, 24966u, 22795u, 20971u, 19418u, 18077u, 16912u
};

uint32_t BoardQ_RecipQ20(uint16_t value)
{
  uint16_t normalized;
  uint16_t x_q15;
  uint16_t y_q14;
  uint8_t shift = 0u;
  uint8_t index;
  int32_t product;

  if (value == 0u)
  {
    return 0xFFFFFFFFu; /* caller contract: value >= 1 */
  }

  normalized = value;
  while ((normalized & 0x8000u) == 0u)
  {
    normalized = (uint16_t)(normalized << 1);
    shift++;
  }

  x_q15 = (uint16_t)(normalized >> 1);          /* X in Q15, 0.5 .. 1.0 */
  index = (uint8_t)((normalized >> 12) - 8u);   /* 0..7 */
  y_q14 = s_recip_seed_q14[index];              /* 1/X in Q14, 1.0 .. 2.0 */

  product = ((int32_t)x_q15 * (int32_t)y_q14) >> 15;              /* X*Y Q14 */
  y_q14 = (uint16_t)(((int32_t)y_q14 * (int32_t)(32768 - product)) >> 14);

  product = ((int32_t)x_q15 * (int32_t)y_q14) >> 15;
  y_q14 = (uint16_t)(((int32_t)y_q14 * (int32_t)(32768 - product)) >> 14);

  /* round to Q20: 0.5 LSB = 0x200 */
  return (((uint32_t)y_q14 << shift) + 0x200u) >> 10;
}
