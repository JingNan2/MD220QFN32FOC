/**
  ******************************************************************************
  * @file    board_qmath.c
  * @brief   Q20 reciprocal for Cortex-M0 (MUL + shift, no HW divider).
  *          Called from app_stage.c and board_spd.c only.
  ******************************************************************************
  */
#include "board_qmath.h"

uint32_t BoardQ_RecipQ20(uint16_t value)
{
  /* 统一走内联实现（二分归一化与原 while 全量输入逐位一致），避免两份算法漂移 */
  return BoardQ_RecipQ20Fast(value);
}
