/**
  ******************************************************************************
  * @file    board_il.h
  * @brief   Stage3: Clarke/Park + Id/Iq PI + Us->SVPWM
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
  int16_t ialpha;
  int16_t ibeta;
  int16_t id;
  int16_t iq;
  int16_t ud;
  int16_t uq;
  int16_t id_ref;
  int16_t iq_ref;
  uint16_t percent;
  int16_t  dq_ang;     /* atan2(uq,ud) Q16 */
  uint16_t e_ang;      /* park / rotor angle */
  uint16_t svm_ang;    /* e_ang + dq_ang */
  int16_t  ualpha;     /* this-cycle Ualpha Q15 */
  int16_t  ubeta;
  int16_t  ualpha_old;
  int16_t  ubeta_old;
} BoardIl_t;

extern BoardIl_t g_il;

void BoardIl_Init(void);
void BoardIl_Reset(void);
/* Call each PWM: iu/iv IRAW, e_ang Q16 rotor (d-axis) */
void BoardIl_Step(int16_t iu, int16_t iv, uint16_t e_ang);

#ifdef __cplusplus
}
#endif

#endif
