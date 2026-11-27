/**
  ******************************************************************************
  * @file    board_spd.h
  * @brief   Stage4: Hall mech RPM estimate + speed PI -> iq_ref
  ******************************************************************************
  */
#ifndef __BOARD_SPD_H
#define __BOARD_SPD_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  int16_t spd_fb;     /* mech rpm LPF */
  int16_t spd_ref;
  int16_t iq_cmd;     /* speed PI out */
  uint16_t edge_ms;   /* last Hall edge period */
} BoardSpd_t;

extern BoardSpd_t g_spd;

void BoardSpd_Init(void);
void BoardSpd_Reset(void);
/* After handoff: keep torque, set fb (avoid Iq hole) */
void BoardSpd_Seed(int16_t rpm_fb, int16_t iq0);
/* Hall state change; now_tick = g_board.jeoseq_count (PWM rate). */
void BoardSpd_OnHallEdge(uint8_t hall_st, uint32_t now_tick);
/* Timeout / age: call every 1ms */
void BoardSpd_On1ms(uint32_t now_ms);
/* Optional alt rpm blend when Hall fb weak (unused in Hall-only) */
void BoardSpd_BlendFb(int16_t rpm_alt);
/* Speed PI period (e.g. 10ms). enable=0 holds iq_cmd=0 and resets PI. */
void BoardSpd_Run(uint8_t enable);

#ifdef __cplusplus
}
#endif

#endif
