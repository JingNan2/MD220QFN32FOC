/**
  ******************************************************************************
  * @file    board_spd.h
  * @brief   Hall edge -> mechanical rpm; speed PI -> iq command.
  *          Called from app_stage.c (edge at 16 kHz, rpm/PI in the 1 ms task).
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
  int16_t speed_fb_rpm;     /* signed mech rpm: + = dir_inv command direction */
  int16_t speed_ref_rpm;    /* mechanical speed target, rpm */
  int16_t iq_cmd_cnt;       /* speed PI output, ADC counts */
  uint16_t edge_period_ms;  /* last Hall edge period, ms */
} BoardSpd_t;

extern BoardSpd_t g_spd;

/* Per Hall state duration in PWM ticks, index 1..6 (0 unused). Diagnostic. */
extern volatile uint16_t hall_sector_ticks[7];
extern volatile uint16_t hall_sector_avg_ticks[7];

/* Learned per-step Hall geometry (index = step 0..5 in rotation order).
   ofs_q16 = base angle offset vs step*60deg; scale_q8 = width/60deg (256 nom).
   geom_valid = 1 once all six sectors have been measured. */
extern volatile uint16_t hall_step_ofs_q16[6];
extern volatile uint16_t hall_step_scale_q8[6];
extern volatile uint8_t  hall_step_geom_valid;

void BoardSpd_Init(void);
void BoardSpd_Reset(void);
/* After handoff: seed speed feedback and integrator to avoid an iq hole. */
void BoardSpd_Seed(int16_t rpm_feedback, int16_t iq_seed);
/* Hall state change; now_tick = g_board.jeoseq_count (PWM rate). */
void BoardSpd_OnHallEdge(uint8_t hall_state, uint32_t now_tick);
/* Timeout / rpm update, call every 1 ms. */
void BoardSpd_On1ms(void);
/* Speed PI period (10 ms). enable=0 holds iq_cmd=0 and resets the PI. */
void BoardSpd_Run(uint8_t enable);

#ifdef __cplusplus
}
#endif

#endif
