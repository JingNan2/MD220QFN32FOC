/**
  ******************************************************************************
  * @file    board_svm.c
  * @brief   Minimal center-aligned SVPWM (ZFSZDZ UsOut style).
  ******************************************************************************
  */
#include "board_svm.h"
#include "board_cfg.h"
#include "board_pwm.h"
#include "board_sintab.h"

#define BOARD_SIN60_Q15   ((int16_t)28378) /* 0.86603 * 32767 */
#define BOARD_SVM_T       ((uint16_t)(BOARD_PWM_PERIOD << 1))

static const uint8_t s_vec_map[7][4] = {
  {0, 0, 0, 0},
  {2, 1, 0, 0},
  {2, 0, 1, 0},
  {0, 0, 1, 1},
  {0, 1, 2, 0},
  {1, 1, 2, 1},
  {1, 0, 0, 1},
};
static const uint8_t s_ccr_map[7][3] = {
  {0, 0, 0},
  {0, 1, 2},
  {1, 0, 2},
  {2, 0, 1},
  {2, 1, 0},
  {1, 2, 0},
  {0, 2, 1},
};

static int16_t s_sin;
static int16_t s_cos;
static int16_t s_ux, s_uy, s_uz;
static uint16_t s_ta, s_tb, s_tc;

int32_t BoardSvm_CalSinCos(int16_t qA)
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

static int16_t Board_Q15Mul(int16_t a, int16_t b)
{
  return (int16_t)(((int32_t)a * (int32_t)b) >> 15);
}

void BoardSvm_Init(void)
{
  s_sin = 0;
  s_cos = 32767;
  BoardPwm_EnableAll();
  BoardPwm_SetTestMidDuty();
}

void BoardSvm_UsOut(uint16_t percent, uint16_t angle)
{
  int32_t pack;
  int16_t half_s;
  int16_t s60c;
  uint8_t sec;
  int16_t u[3];
  uint16_t t[3];
  const uint8_t *vm;
  const uint8_t *cm;
  int16_t sa;
  int16_t sb;
  uint16_t a, b;
  uint32_t mt, ta, tb;
  uint16_t ta_h, tb_h, half_t;
  uint16_t ccr1, ccr2, ccr3, ccr_max;

  pack = BoardSvm_CalSinCos((int16_t)angle);
  s_sin = (int16_t)(pack >> 16);
  s_cos = (int16_t)(pack & 0xFFFF);

  half_s = (int16_t)(s_sin >> 1);
  s60c = Board_Q15Mul(s_cos, BOARD_SIN60_Q15);
  s_ux = s_sin;
  s_uy = (int16_t)(half_s + s60c);
  s_uz = (int16_t)(half_s - s60c);

  sec = (uint8_t)(((uint32_t)angle * 6u) >> 16) + 1u;
  if (sec > 6u)
  {
    sec = 6u;
  }

  u[0] = s_ux;
  u[1] = s_uy;
  u[2] = s_uz;

  if (percent > 60000u)
  {
    percent = 60000u;
  }

  vm = s_vec_map[sec];
  cm = s_ccr_map[sec];
  sa = (vm[1] != 0u) ? (int16_t)(-u[vm[0]]) : u[vm[0]];
  sb = (vm[3] != 0u) ? (int16_t)(-u[vm[2]]) : u[vm[2]];

  a = (sa < 0) ? 0u : (uint16_t)sa;
  b = (sb < 0) ? 0u : (uint16_t)sb;
  mt = (uint32_t)percent * (uint32_t)BOARD_SVM_T;
  ta = (mt >> 16) * (uint32_t)a;
  tb = (mt >> 16) * (uint32_t)b;
  ta_h = (uint16_t)(ta >> 16);
  tb_h = (uint16_t)(tb >> 16);
  half_t = (uint16_t)(BOARD_SVM_T >> 1);
  s_tc = (uint16_t)(((uint16_t)(half_t - ta_h - tb_h)) >> 1);
  s_tb = (uint16_t)(s_tc + tb_h);
  s_ta = (uint16_t)(s_tb + ta_h);

  t[0] = s_ta;
  t[1] = s_tb;
  t[2] = s_tc;
  ccr1 = t[cm[0]];
  ccr2 = t[cm[1]];
  ccr3 = t[cm[2]];

  if (ccr1 < BOARD_PWM_DEADTIME) { ccr1 = BOARD_PWM_DEADTIME; }
  if (ccr2 < BOARD_PWM_DEADTIME) { ccr2 = BOARD_PWM_DEADTIME; }
  if (ccr3 < BOARD_PWM_DEADTIME) { ccr3 = BOARD_PWM_DEADTIME; }
  ccr_max = (uint16_t)((BOARD_SVM_T >> 1) - BOARD_PWM_DEADTIME);
  if (ccr1 > ccr_max) { ccr1 = ccr_max; }
  if (ccr2 > ccr_max) { ccr2 = ccr_max; }
  if (ccr3 > ccr_max) { ccr3 = ccr_max; }

  BoardPwm_EnableAll();
  BoardPwm_SetCompareUVW(ccr1, ccr2, ccr3);
}
