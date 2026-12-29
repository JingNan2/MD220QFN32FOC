/**
  ******************************************************************************
  * @file    board_il.h
  * @brief   Stage3: Clarke/Park + Id/Iq PI + Uab -> SVPWM.
  *          Called from app_stage.c every PWM tick (16 kHz).
  ******************************************************************************
  */
#ifndef __BOARD_IL_H
#define __BOARD_IL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  int16_t id;          /* measured d current, ADC counts */
  int16_t iq;          /* measured q current, ADC counts */
  int16_t ud_q15;      /* d voltage, Q15 modulation */
  int16_t uq_q15;      /* q voltage, Q15 modulation */
  int16_t id_ref;      /* d current command, ADC counts */
  int16_t iq_ref;      /* q current command, ADC counts */
  int16_t ud_ff;       /* d-axis decoupling feedforward, Q15 (debug) */
  int16_t uq_ff;       /* q-axis decoupling feedforward, Q15 (debug) */
  uint8_t decouple_en; /* 1 = feedforward allowed (set in HALL_LOCK only) */
} BoardIl_t;

extern BoardIl_t g_il;
/* Runtime A/B switch for decoupling feedforward (1=allow in Hall lock, 0=off). */
extern volatile uint8_t decouple_user_en;
/* Runtime current-loop PI gains: P = (cur_kp_q4*err)>>4, acc_q8 += cur_ki_q8*err. */
extern volatile int32_t cur_kp_q4;
extern volatile int32_t cur_ki_q8;

void BoardIl_Init(void);
void BoardIl_Reset(void);
/* Call at 1 ms; division stays outside the PWM ISR. */
void BoardIl_UpdateDecoupling(uint16_t udc_raw);
/* Call every PWM: iu/iv in ADC counts, electrical_angle_q16 is the rotor angle. */
void BoardIl_Step(int16_t iu, int16_t iv, uint16_t electrical_angle_q16);

#ifdef __cplusplus
}
#endif

#endif
