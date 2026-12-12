/**
  ******************************************************************************
  * @file    board_il.c
  * @brief   Hall FOC current loop (Id* = 0, Iq* from speed loop / Watch).
  *          Called by app_stage.c every PWM tick (16 kHz).
  ******************************************************************************
  */
#include "board_il.h"
#include "board_cfg.h"
#include "board_pi.h"
#include "board_svm.h"
#include "board_spd.h"

BoardIl_t g_il;

static BoardPi_t s_pi_id;
static BoardPi_t s_pi_iq;

#if (BOARD_DECOUPLE_EN != 0)
static int16_t s_ff_ud;   /* low-passed d-axis feedforward */
static int16_t s_ff_uq;   /* low-passed q-axis feedforward */
static volatile uint32_t s_ff_k_q16_pack;
#endif

#define ONE_DIV_SQRT3_Q16   (37837)   /* 1/sqrt(3) in Q16 */

void BoardIl_Init(void)
{
  int16_t limit_q15 = (int16_t)(BOARD_IL_PCT_MAX >> 1);

  BoardPi_Init(&s_pi_id, BOARD_PI_ID_KP, BOARD_PI_ID_KI, BOARD_PI_KC,
               limit_q15, (int16_t)(-limit_q15));
  BoardPi_Init(&s_pi_iq, BOARD_PI_IQ_KP, BOARD_PI_IQ_KI, BOARD_PI_KC,
               limit_q15, (int16_t)(-limit_q15));

  g_il.id = 0;
  g_il.iq = 0;
  g_il.ud_q15 = 0;
  g_il.uq_q15 = 0;
  BoardIl_Reset();
}

void BoardIl_UpdateDecoupling(uint16_t udc_raw)
{
#if (BOARD_DECOUPLE_EN != 0)
  uint32_t kq;
  uint32_t kd;

  if (udc_raw < BOARD_UDC_LVP_CNT)
  {
    s_ff_k_q16_pack = 0u;
    return;
  }
  kq = BOARD_DECOUPLE_KQ_NUM / (uint32_t)udc_raw;
  kd = BOARD_DECOUPLE_KD_NUM / (uint32_t)udc_raw;
  if (kq > 65535u) kq = 65535u;
  if (kd > 65535u) kd = 65535u;
  s_ff_k_q16_pack = (kd << 16) | kq;
#else
  (void)udc_raw;
#endif
}

void BoardIl_Reset(void)
{
  BoardPi_Reset(&s_pi_id);
  BoardPi_Reset(&s_pi_iq);
  g_il.ud_q15 = 0;
  g_il.uq_q15 = 0;
  g_il.id_ref = 0;
  g_il.iq_ref = 0;
  g_il.ud_ff = 0;
  g_il.uq_ff = 0;
  g_il.decouple_en = 0u;
#if (BOARD_DECOUPLE_EN != 0)
  s_ff_ud = 0;
  s_ff_uq = 0;
#endif
}

RAM_FN static void Il_ClarkePark(int16_t iu, int16_t iv,
                                 int16_t sin_q15, int16_t cos_q15,
                                 int16_t *id, int16_t *iq)
{
  int32_t clarke_u_term;
  int32_t clarke_v_term;
  int16_t ialpha;
  int16_t ibeta;

  ialpha = iu;
  clarke_u_term = (int32_t)ONE_DIV_SQRT3_Q16 * (int32_t)iu;
  clarke_v_term = (int32_t)ONE_DIV_SQRT3_Q16 * (int32_t)iv;
  clarke_v_term += clarke_v_term;
  clarke_u_term += clarke_v_term;
  ibeta = (int16_t)(clarke_u_term >> 16);

  *id = (int16_t)((((int32_t)ialpha * (int32_t)cos_q15) +
                   ((int32_t)ibeta * (int32_t)sin_q15)) >> 15);
  *iq = (int16_t)(((-(int32_t)ialpha * (int32_t)sin_q15) +
                   ((int32_t)ibeta * (int32_t)cos_q15)) >> 15);
#if (BOARD_IQ_SIGN < 0)
  *iq = (int16_t)(-*iq);
#endif
}

/* d-axis priority; integer square root runs only on vector saturation. */
RAM_FN static void Il_LimitVoltage(int32_t *ud_q15, int32_t *uq_q15)
{
  const int32_t limit = (int32_t)(BOARD_IL_PCT_MAX >> 1);
  uint32_t room;
  uint32_t root;
  uint32_t bit;

  if (*ud_q15 > limit) *ud_q15 = limit;
  else if (*ud_q15 < -limit) *ud_q15 = -limit;
  if (*uq_q15 > limit) *uq_q15 = limit;
  else if (*uq_q15 < -limit) *uq_q15 = -limit;

  room = (uint32_t)(limit * limit - *ud_q15 * *ud_q15);
  if ((uint32_t)(*uq_q15 * *uq_q15) <= room) return;

  root = 0u;
  for (bit = 1u << 28; bit != 0u; bit >>= 2)
  {
    if (room >= root + bit)
    {
      room -= root + bit;
      root = (root >> 1) + bit;
    }
    else
    {
      root >>= 1;
    }
  }
  *uq_q15 = (*uq_q15 < 0) ? -(int32_t)root : (int32_t)root;
}

RAM_FN static void Il_InversePark(int16_t ud_q15, int16_t uq_q15,
                                  int16_t sin_q15, int16_t cos_q15,
                                  int16_t *ualpha, int16_t *ubeta)
{
  *ualpha = (int16_t)((((int32_t)ud_q15 * (int32_t)cos_q15) -
                       ((int32_t)uq_q15 * (int32_t)sin_q15)) >> 15);
  *ubeta = (int16_t)((((int32_t)ud_q15 * (int32_t)sin_q15) +
                      ((int32_t)uq_q15 * (int32_t)cos_q15)) >> 15);
}

#if (BOARD_DECOUPLE_EN != 0)
/* Split Q16 multiplication avoids signed overflow without 64-bit helpers. */
RAM_FN static int32_t Il_FfTerm(int16_t cur, int16_t rpm, uint16_t k_q16)
{
  int32_t product = (int32_t)cur * (int32_t)rpm;
  uint32_t magnitude = (product < 0) ? (uint32_t)(-product) : (uint32_t)product;
  uint32_t value = (magnitude >> 16) * (uint32_t)k_q16;

  value += ((magnitude & 65535u) * (uint32_t)k_q16) >> 16;
  return (product < 0) ? -(int32_t)value : (int32_t)value;
}

RAM_FN static int32_t Il_ClampFf(int32_t v)
{
  const int32_t lim = (int32_t)BOARD_DECOUPLE_LIMIT;

  if (v > lim)
  {
    return lim;
  }
  if (v < -lim)
  {
    return -lim;
  }
  return v;
}

/* Round the magnitude symmetrically so the filter reaches zero exactly. */
RAM_FN static int16_t Il_FilterFf(int16_t state, int16_t target)
{
  int32_t delta = (int32_t)target - (int32_t)state;

  if (delta > 0) state = (int16_t)(state + ((delta + 7) >> 3));
  else if (delta < 0) state = (int16_t)(state - ((-delta + 7) >> 3));
  return state;
}
#endif

RAM_FN void BoardIl_Step(int16_t iu, int16_t iv, uint16_t electrical_angle_q16)
{
  int32_t sin_cos_pack;
  int16_t sin_q15;
  int16_t cos_q15;
  int16_t id;
  int16_t iq;
  int32_t ud_q15;
  int32_t uq_q15;
  int32_t ud_requested;
  int32_t uq_requested;
  int16_t ualpha;
  int16_t ubeta;

  sin_cos_pack = BoardSvm_CalSinCos((int16_t)electrical_angle_q16);
  sin_q15 = (int16_t)(sin_cos_pack >> 16);
  cos_q15 = (int16_t)(sin_cos_pack & 0xFFFF);

  Il_ClarkePark(iu, iv, sin_q15, cos_q15, &id, &iq);
  g_il.id = id;
  g_il.iq = iq;

  s_pi_id.in_ref = g_il.id_ref;
  s_pi_id.in_feb = id;
  BoardPi_Run(&s_pi_id);
  s_pi_iq.in_ref = g_il.iq_ref;
  s_pi_iq.in_feb = iq;
  BoardPi_Run(&s_pi_iq);

  ud_q15 = s_pi_id.out;
  uq_q15 = s_pi_iq.out;
  g_il.ud_ff = 0;
  g_il.uq_ff = 0;

#if (BOARD_DECOUPLE_EN != 0)
  /* Park convention: d feedforward negative, q feedforward positive. */
  if (g_il.decouple_en != 0u)
  {
    int16_t rpm = g_spd.speed_fb_rpm;
    uint32_t coefficients = s_ff_k_q16_pack;
    int16_t ff_d = (int16_t)Il_ClampFf(-Il_FfTerm(iq, rpm, (uint16_t)coefficients));
    int16_t ff_q = (int16_t)Il_ClampFf(Il_FfTerm(id, rpm, (uint16_t)(coefficients >> 16)));

    s_ff_ud = Il_FilterFf(s_ff_ud, ff_d);
    s_ff_uq = Il_FilterFf(s_ff_uq, ff_q);
  }
  else
  {
    s_ff_ud = Il_FilterFf(s_ff_ud, 0);
    s_ff_uq = Il_FilterFf(s_ff_uq, 0);
  }
  g_il.ud_ff = s_ff_ud;
  g_il.uq_ff = s_ff_uq;
  ud_q15 += (int32_t)s_ff_ud;
  uq_q15 += (int32_t)s_ff_uq;
#endif

  ud_requested = ud_q15;
  uq_requested = uq_q15;
  Il_LimitVoltage(&ud_q15, &uq_q15);
  /* PI already accounts for its own clamp; add only downstream saturation. */
  s_pi_id.integrator_q15 += (ud_q15 - ud_requested) * (int32_t)s_pi_id.kc_q15;
  s_pi_iq.integrator_q15 += (uq_q15 - uq_requested) * (int32_t)s_pi_iq.kc_q15;
  g_il.ud_q15 = (int16_t)ud_q15;
  g_il.uq_q15 = (int16_t)uq_q15;

  Il_InversePark((int16_t)ud_q15, (int16_t)uq_q15, sin_q15, cos_q15, &ualpha, &ubeta);
  BoardSvm_UsOutAB(ualpha, ubeta);
}
