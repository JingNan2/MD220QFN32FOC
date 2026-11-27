/**
  ******************************************************************************
  * @file    board_pi.h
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
  int16_t kp;
  int16_t ki;
  int16_t kc;
  int16_t out_max;
  int16_t out_min;
  int16_t in_ref;
  int16_t in_feb;
  int16_t out;
  int32_t sum;
} BoardPi_t;

void BoardPi_Init(BoardPi_t *pi, int16_t kp, int16_t ki, int16_t kc,
                  int16_t out_max, int16_t out_min);
void BoardPi_Reset(BoardPi_t *pi);
void BoardPi_Run(BoardPi_t *pi);

#ifdef __cplusplus
}
#endif

#endif
