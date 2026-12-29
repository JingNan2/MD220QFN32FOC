/**
  ******************************************************************************
  * @file    board_svm.c
  * @brief   Center-aligned SVPWM, direct Ualpha/Ubeta input (min-max ZSI).
  *          No trig, no division on the output path.
  ******************************************************************************
  */
#include "board_svm.h"
#include "board_cfg.h"
#include "board_pwm.h"
#include "board_sintab.h"

#define BOARD_SQRT3_Q15   ((int32_t)56756)  /* 1.73205 * 32768 */

RAM_HOT int32_t BoardSvm_CalSinCos(int16_t qA)
{
  uint16_t angle = (uint16_t)qA;
  uint16_t quad = (uint16_t)(angle >> 14);
  uint16_t idx = (uint16_t)((angle & 0x3FFFu) >> 5);
  int16_t s = SinQuad[idx];
  int16_t c = SinQuad[(uint16_t)(BOARD_SINQUAD_N - 1u - idx)];
  int16_t sn;
  int16_t cs;
  uint32_t pack;

  switch (quad)
  {
    case 0u: sn = s; cs = c; break;
    case 1u: sn = c; cs = (int16_t)(-s); break;
    case 2u: sn = (int16_t)(-s); cs = (int16_t)(-c); break;
    default: sn = (int16_t)(-c); cs = s; break;
  }
  pack = ((uint32_t)(uint16_t)sn) << 16;
  pack |= (uint32_t)(uint16_t)cs;
  return (int32_t)pack;
}

void BoardSvm_Init(void)
{
  BoardPwm_EnableAll();
  BoardPwm_SetTestMidDuty();
}

/* ualpha_q15/ubeta_q15: same units as ud_q15/uq_q15,
   full scale = BOARD_IL_PCT_MAX/2 (~80% modulation depth). */
RAM_HOT static void Svm_InverseClarke(int16_t ualpha_q15, int16_t ubeta_q15,
                                     int32_t *ua, int32_t *ub, int32_t *uc)
{
  int32_t ubeta_sqrt3;

  ubeta_sqrt3 = ((int32_t)ubeta_q15 * BOARD_SQRT3_Q15) >> 15;
  *ua = (int32_t)ualpha_q15;
  *ub = ((int32_t)(-ualpha_q15) + ubeta_sqrt3) >> 1;
  *uc = ((int32_t)(-ualpha_q15) - ubeta_sqrt3) >> 1;
}

RAM_HOT static void Svm_ZeroSequence(int32_t *ua, int32_t *ub, int32_t *uc)
{
  int32_t maximum;
  int32_t minimum;
  int32_t midpoint;

  maximum = (*ua > *ub) ? *ua : *ub;
  maximum = (maximum > *uc) ? maximum : *uc;
  minimum = (*ua < *ub) ? *ua : *ub;
  minimum = (minimum < *uc) ? minimum : *uc;
  midpoint = (maximum + minimum) >> 1;
  *ua -= midpoint;
  *ub -= midpoint;
  *uc -= midpoint;
}

RAM_HOT static int32_t Svm_PhaseToCcr(int32_t phase_q15)
{
  const int32_t half_period = (int32_t)(BOARD_PWM_PERIOD >> 1);
  const int32_t ccr_max = (int32_t)BOARD_PWM_PERIOD - (int32_t)BOARD_PWM_DEADTIME;
  int32_t ccr;

  /* (2/sqrt3) = 1 + 2535/16384 keeps the product inside int32 */
  ccr = (phase_q15 * (int32_t)BOARD_PWM_PERIOD) >> 16;
  ccr += (ccr * 2535) >> 14;
  ccr += half_period;

  if (ccr < (int32_t)BOARD_PWM_DEADTIME)
  {
    ccr = (int32_t)BOARD_PWM_DEADTIME;
  }
  else if (ccr > ccr_max)
  {
    ccr = ccr_max;
  }
  return ccr;
}

RAM_HOT void BoardSvm_UsOutAB(int16_t ualpha_q15, int16_t ubeta_q15)
{
  int32_t ua;
  int32_t ub;
  int32_t uc;

  Svm_InverseClarke(ualpha_q15, ubeta_q15, &ua, &ub, &uc);
  Svm_ZeroSequence(&ua, &ub, &uc);

  BoardPwm_EnableAll();
  BoardPwm_SetCompareUVW((uint16_t)Svm_PhaseToCcr(ua),
                         (uint16_t)Svm_PhaseToCcr(ub),
                         (uint16_t)Svm_PhaseToCcr(uc));
}
