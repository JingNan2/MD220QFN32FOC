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

RAM_FN int32_t BoardSvm_CalSinCos(int16_t qA)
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

/* ualpha/ubeta: same units as ud/uq, full scale = BOARD_IL_PCT_MAX/2.
   |u| = 26214 maps to the legacy pct=52428 (~80%) modulation depth. */
RAM_FN void BoardSvm_UsOutAB(int16_t ualpha, int16_t ubeta)
{
  int32_t ua;
  int32_t ub;
  int32_t uc;
  int32_t ub3;
  int32_t mx;
  int32_t mn;
  int32_t ccr1;
  int32_t ccr2;
  int32_t ccr3;
  const int32_t half_t  = (int32_t)(BOARD_PWM_PERIOD >> 1);
  const int32_t ccr_max = (int32_t)BOARD_PWM_PERIOD - (int32_t)BOARD_PWM_DEADTIME;

  /* inverse Clarke */
  ub3 = ((int32_t)ubeta * BOARD_SQRT3_Q15) >> 15;
  ua = (int32_t)ualpha;
  ub = ((int32_t)(-ualpha) + ub3) >> 1;
  uc = ((int32_t)(-ualpha) - ub3) >> 1;

  /* min-max zero-sequence injection (centered SVPWM) */
  mx = (ua > ub) ? ua : ub;
  mx = (mx > uc) ? mx : uc;
  mn = (ua < ub) ? ua : ub;
  mn = (mn < uc) ? mn : uc;
  mn = (int32_t)((mx + mn) >> 1);
  ua -= mn;
  ub -= mn;
  uc -= mn;

  /* duty: dev = u_inj * T * (2/sqrt3) / 65536; |u|=26214 -> legacy m=0.8.
     (2/sqrt3)=1.1547 split as 1 + 2535/16384 to stay in int32. */
  ccr1 = (ua * (int32_t)BOARD_PWM_PERIOD) >> 16;
  ccr2 = (ub * (int32_t)BOARD_PWM_PERIOD) >> 16;
  ccr3 = (uc * (int32_t)BOARD_PWM_PERIOD) >> 16;
  ccr1 += (ccr1 * 2535) >> 14;
  ccr2 += (ccr2 * 2535) >> 14;
  ccr3 += (ccr3 * 2535) >> 14;
  ccr1 += half_t;
  ccr2 += half_t;
  ccr3 += half_t;

  if (ccr1 < (int32_t)BOARD_PWM_DEADTIME) { ccr1 = (int32_t)BOARD_PWM_DEADTIME; }
  else if (ccr1 > ccr_max)                { ccr1 = ccr_max; }
  if (ccr2 < (int32_t)BOARD_PWM_DEADTIME) { ccr2 = (int32_t)BOARD_PWM_DEADTIME; }
  else if (ccr2 > ccr_max)                { ccr2 = ccr_max; }
  if (ccr3 < (int32_t)BOARD_PWM_DEADTIME) { ccr3 = (int32_t)BOARD_PWM_DEADTIME; }
  else if (ccr3 > ccr_max)                { ccr3 = ccr_max; }

  BoardPwm_EnableAll();
  BoardPwm_SetCompareUVW((uint16_t)ccr1, (uint16_t)ccr2, (uint16_t)ccr3);
}
