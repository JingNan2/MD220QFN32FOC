/**
  ******************************************************************************
  * @file    board_pi.c
  * @brief   Q15 PI with anti-windup (ZFSZDZ style).
  ******************************************************************************
  */
#include "board_pi.h"

void BoardPi_Init(BoardPi_t *pi, int16_t kp, int16_t ki, int16_t kc,
                  int16_t out_max, int16_t out_min)
{
  pi->kp = kp;
  pi->ki = ki;
  pi->kc = kc;
  pi->out_max = out_max;
  pi->out_min = out_min;
  pi->in_ref = 0;
  pi->in_feb = 0;
  pi->out = 0;
  pi->sum = 0;
}

void BoardPi_Reset(BoardPi_t *pi)
{
  pi->out = 0;
  pi->sum = 0;
  pi->in_ref = 0;
  pi->in_feb = 0;
}

__attribute__((section("RAMCODE1"))) void BoardPi_Run(BoardPi_t *pi)
{
  int16_t err;
  int32_t u;
  int32_t out_temp;
  int16_t sat_err;

  err = (int16_t)(pi->in_ref - pi->in_feb);//1.err = in_ref - in_feb
  u = (int32_t)pi->kp * (int32_t)err;			 //2.u = kp*err + sum
  u += pi->sum;														 
  out_temp = u >> 15;											

  if (out_temp > (int32_t)pi->out_max)		 //3.clamp -> pi->out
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

  u = (int32_t)err * (int32_t)pi->ki;			//4.u = err*ki
  sat_err = (int16_t)(out_temp - (int32_t)pi->out);//5.sat_err = out_temp - out
  u -= (int32_t)sat_err * (int32_t)pi->kc;				//u -= sat_err*kc
  pi->sum = u + pi->sum;
}
