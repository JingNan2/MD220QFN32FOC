/**
  ******************************************************************************
  * @file    board_svm.h
  * @brief   Minimal SVPWM (UsOut) for Stage2+.
  ******************************************************************************
  */
#ifndef __BOARD_SVM_H
#define __BOARD_SVM_H

#include <stdint.h>
#include "board_cfg.h"
#include "board_pwm.h"
#include "board_sintab.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BOARD_SQRT3_Q15   ((int32_t)56756)  /* 1.73205 * 32768 */

void BoardSvm_Init(void);
/* ualpha_q15/ubeta_q15: ud/uq units, full scale = BOARD_IL_PCT_MAX/2 */
void BoardSvm_UsOutAB(int16_t ualpha_q15, int16_t ubeta_q15);
/* pack: hi=sin Q15, lo=cos Q15 */
int32_t BoardSvm_CalSinCos(int16_t angle);

/* 内联版 sin/cos 查表：与 BoardSvm_CalSinCos 公式逐行一致，供电流环纯 Flash 内联消除调用栈溢出 */
static __forceinline int32_t BoardSvm_CalSinCosFast(int16_t qA)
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

static __forceinline int32_t Svm_PhaseToCcrFast(int32_t phase_q15)
{
  const int32_t half_period = (int32_t)(BOARD_PWM_PERIOD >> 1);
  const int32_t ccr_max = (int32_t)BOARD_PWM_PERIOD - (int32_t)BOARD_PWM_DEADTIME;
  int32_t ccr;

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

/* 内联版 SVPWM 输出：与 BoardSvm_UsOutAB 公式逐行一致，直接以局部变量传递三相值避免取地址落栈 */
static __forceinline void BoardSvm_UsOutABFast(int16_t ualpha_q15, int16_t ubeta_q15)
{
  int32_t ubeta_sqrt3 = ((int32_t)ubeta_q15 * BOARD_SQRT3_Q15) >> 15;
  int32_t ua = (int32_t)ualpha_q15;
  int32_t ub = ((int32_t)(-ualpha_q15) + ubeta_sqrt3) >> 1;
  int32_t uc = ((int32_t)(-ualpha_q15) - ubeta_sqrt3) >> 1;
  int32_t maximum = (ua > ub) ? ua : ub;
  int32_t minimum = (ua < ub) ? ua : ub;
  int32_t midpoint;
  uint16_t ccr_u;
  uint16_t ccr_v;
  uint16_t ccr_w;

  maximum = (maximum > uc) ? maximum : uc;
  minimum = (minimum < uc) ? minimum : uc;
  midpoint = (maximum + minimum) >> 1;
  ccr_u = (uint16_t)Svm_PhaseToCcrFast(ua - midpoint);
  ccr_v = (uint16_t)Svm_PhaseToCcrFast(ub - midpoint);
  ccr_w = (uint16_t)Svm_PhaseToCcrFast(uc - midpoint);
  BoardPwm_EnableAll();
  BoardPwm_SetCompareUVW(ccr_u, ccr_v, ccr_w);
}

#ifdef __cplusplus
}
#endif

#endif
