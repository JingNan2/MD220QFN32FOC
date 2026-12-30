/**
  ******************************************************************************
  * @file    board_svm.c
  * @brief   Center-aligned SVPWM, direct Ualpha/Ubeta input (min-max ZSI).
  *          No trig, no division on the output path.
  ******************************************************************************
  */
#include "board_svm.h"

int32_t BoardSvm_CalSinCos(int16_t qA)
{
  return BoardSvm_CalSinCosFast(qA);
}

void BoardSvm_Init(void)
{
  BoardPwm_EnableAll();
  BoardPwm_SetTestMidDuty();
}

/* ualpha_q15/ubeta_q15: same units as ud_q15/uq_q15,
   full scale = BOARD_IL_PCT_MAX/2 (~80% modulation depth). */
void BoardSvm_UsOutAB(int16_t ualpha_q15, int16_t ubeta_q15)
{
  BoardSvm_UsOutABFast(ualpha_q15, ubeta_q15);
}
