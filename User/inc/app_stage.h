#ifndef __APP_STAGE_H
#define __APP_STAGE_H

#include <stdint.h>
#include "board_cfg.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Unified fault code (mirrors the official mcFaultType idea).
   fault_code = latest latched fault, fault_flags = history bitmask. */
typedef enum
{
  FAULT_NONE = 0,
  FAULT_OCP_HW,     /* COMP -> TIM1 break latched */
  FAULT_OCP_SW,     /* 1 ms software overcurrent */
  FAULT_HALL_LOST,  /* Hall edge timeout / invalid state */
  FAULT_ISR_OVF,    /* ADC ISR exceeded PWM budget */
  FAULT_RETRY_LIMIT,/* too many OCP re-enable attempts */
  FAULT_OVP,        /* reserved (not implemented on this board) */
  FAULT_LVP,        /* reserved */
  FAULT_STALL       /* reserved */
} FaultCode_t;

extern volatile uint8_t  fault_code;
extern volatile uint16_t fault_flags;

void AppStage_Init(void);
void AppStage_On1ms(void);
void AppStage_OnPwmTick(void);
void AppStage_Loop(void);
uint8_t AppStage_GetLock(void); /* 1=Hall closed-loop FOC */
uint8_t AppStage_GetState(void); /* 0=IDLE, 1=IF_RUN, 2=HALL_LOCK */
uint8_t AppStage_GetHallInvalid(void); /* 1 ms Hall invalid flag */
int16_t AppStage_GetSpdFb(void);

#ifdef __cplusplus
}
#endif

#endif
