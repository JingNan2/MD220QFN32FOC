/**
  ******************************************************************************
  * @file    board_pi.h
  * @brief   Q15 PI controller with back-calculation anti-windup.
  *          Called by board_il.c (id/iq) and board_spd.c (speed).
  ******************************************************************************
  */
#ifndef __BOARD_PI_H
#define __BOARD_PI_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  int16_t kp_q15;
  int16_t ki_q15;
  int16_t kc_q15;
  int16_t out_max;
  int16_t out_min;
  int16_t in_ref;
  int16_t in_feb;
  int16_t out;
  int32_t integrator_q15;
} BoardPi_t;

void BoardPi_Init(BoardPi_t *pi, int16_t kp_q15, int16_t ki_q15, int16_t kc_q15,
                  int16_t out_max, int16_t out_min);
void BoardPi_Reset(BoardPi_t *pi);
void BoardPi_Run(BoardPi_t *pi);

#ifdef __cplusplus
}
#endif

#endif
