/**
  ******************************************************************************
  * @file    board_il.c
  * @brief   Hall FOC current loop (Id*=0, Iq* from Watch).
  ******************************************************************************
  */
#include "board_il.h"
#include "board_cfg.h"
#include "board_pi.h"
#include "board_svm.h"

BoardIl_t g_il;

static BoardPi_t s_pi_id;
static BoardPi_t s_pi_iq;

#define ONE_DIV_SQRT3   (37837)   /* Q16 */

void BoardIl_Init(void)
{
  int16_t lim = (int16_t)(BOARD_IL_PCT_MAX >> 1);

  BoardPi_Init(&s_pi_id, BOARD_PI_ID_KP, BOARD_PI_ID_KI, BOARD_PI_KC, lim, (int16_t)(-lim));
  BoardPi_Init(&s_pi_iq, BOARD_PI_IQ_KP, BOARD_PI_IQ_KI, BOARD_PI_KC, lim, (int16_t)(-lim));

  g_il.ialpha = 0;
  g_il.ibeta = 0;
  g_il.id = 0;
  g_il.iq = 0;
  g_il.ud = 0;
  g_il.uq = 0;
  g_il.id_ref = 0;
  g_il.iq_ref = 0;
  g_il.percent = 0u;
  g_il.dq_ang = 0;
  g_il.e_ang = 0u;
  g_il.svm_ang = 0u;
  g_il.ualpha = 0;
  g_il.ubeta = 0;
  g_il.ualpha_old = 0;
  g_il.ubeta_old = 0;
}

void BoardIl_Reset(void)
{
  BoardPi_Reset(&s_pi_id);
  BoardPi_Reset(&s_pi_iq);
  g_il.ud = 0;
  g_il.uq = 0;
  g_il.percent = 0u;
  g_il.dq_ang = 0;
}

RAM_FN void BoardIl_Step(int16_t iu, int16_t iv, uint16_t e_ang)
{
  int32_t t_a;
  int32_t t_b;
  int32_t pack;
  int16_t sn;
  int16_t cs;
  int32_t ialpha;
  int32_t ibeta;
  int16_t id;
  int16_t iq;
  int16_t ud;
  int16_t uq;
  int16_t us_max;

  g_il.e_ang = e_ang;

  /* Clarke */
  g_il.ialpha = iu;
  t_a = (int32_t)ONE_DIV_SQRT3 * (int32_t)iu;
  t_b = (int32_t)ONE_DIV_SQRT3 * (int32_t)iv;
  t_b += t_b;
  t_a += t_b;
  g_il.ibeta = (int16_t)(t_a >> 16);

  /* Park @ e_ang */
  pack = BoardSvm_CalSinCos((int16_t)e_ang);
  sn = (int16_t)(pack >> 16);
  cs = (int16_t)(pack & 0xFFFF);
  ialpha = (int32_t)g_il.ialpha;
  ibeta = (int32_t)g_il.ibeta;
  id = (int16_t)(((ialpha * (int32_t)cs) + (ibeta * (int32_t)sn)) >> 15);
  iq = (int16_t)((((-ialpha) * (int32_t)sn) + (ibeta * (int32_t)cs)) >> 15);
#if (BOARD_IQ_SIGN < 0)
  iq = (int16_t)(-iq);
#endif
  g_il.id = id;
  g_il.iq = iq;

  /* PI */
  s_pi_id.in_ref = g_il.id_ref;
  s_pi_id.in_feb = id;
  BoardPi_Run(&s_pi_id);
  s_pi_iq.in_ref = g_il.iq_ref;
  s_pi_iq.in_feb = iq;
  BoardPi_Run(&s_pi_iq);
  ud = s_pi_id.out;
  uq = s_pi_iq.out;

  us_max = (int16_t)(BOARD_IL_PCT_MAX >> 1);
  if (ud > us_max) { ud = us_max; }
  if (ud < (int16_t)(-us_max)) { ud = (int16_t)(-us_max); }
  if (uq > us_max) { uq = us_max; }
  if (uq < (int16_t)(-us_max)) { uq = (int16_t)(-us_max); }
  g_il.ud = ud;
  g_il.uq = uq;

  /* Uab via inverse Park — reuses forward-Park sin/cos (was: 2nd sincos). */
  g_il.ualpha_old = g_il.ualpha;
  g_il.ubeta_old = g_il.ubeta;
  g_il.ualpha = (int16_t)(((ud * (int32_t)cs) - (uq * (int32_t)sn)) >> 15);
  g_il.ubeta = (int16_t)(((ud * (int32_t)sn) + (uq * (int32_t)cs)) >> 15);

  /* SVM straight from Uab: no atan2 division, no magnitude approx,
     no second sin/cos (was: UsOut(pct, svm_ang)). */
  BoardSvm_UsOutAB(g_il.ualpha, g_il.ubeta);
}
