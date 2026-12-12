/**
  ******************************************************************************
  * @file    board_pi.c
  * @brief   Q15 PI with back-calculation anti-windup (ZFSZDZ style).
  *          Called from board_il.c (16 kHz) and board_spd.c (100 Hz).
  ******************************************************************************
  */
#include "board_pi.h"
#include "board_cfg.h"

void BoardPi_Init(BoardPi_t *pi, int16_t kp_q15, int16_t ki_q15, int16_t kc_q15,
                  int16_t out_max, int16_t out_min)
{
  pi->kp_q15 = kp_q15;
  pi->ki_q15 = ki_q15;
  pi->kc_q15 = kc_q15;
  pi->out_max = out_max;
  pi->out_min = out_min;
  pi->in_ref = 0;
  pi->in_feb = 0;
  pi->out = 0;
  pi->integrator_q15 = 0;
}

void BoardPi_Reset(BoardPi_t *pi)
{
  pi->out = 0;
  pi->integrator_q15 = 0;
  pi->in_ref = 0;
  pi->in_feb = 0;
}

RAM_FN void BoardPi_Run(BoardPi_t *pi)
{
  int16_t err;
  int32_t u;
  int32_t out_temp;
  int16_t sat_err;

  err = (int16_t)(pi->in_ref - pi->in_feb);
  u = (int32_t)pi->kp_q15 * (int32_t)err;
  u += pi->integrator_q15;
  out_temp = u >> 15;

  if (out_temp > (int32_t)pi->out_max)
  {
    pi->out = pi->out_max;
  }
  else if (out_temp < (int32_t)pi->out_min)
  {
    pi->out = pi->out_min;
  }
  else
  {
    pi->out = (int16_t)out_temp;
  }

  /* Back-calculation: pull the integrator by kc*(out_temp - out) so a
     saturated output does not keep winding up. */
  u = (int32_t)err * (int32_t)pi->ki_q15;
  sat_err = (int16_t)(out_temp - (int32_t)pi->out);
  u -= (int32_t)sat_err * (int32_t)pi->kc_q15;
  pi->integrator_q15 = u + pi->integrator_q15;
}
