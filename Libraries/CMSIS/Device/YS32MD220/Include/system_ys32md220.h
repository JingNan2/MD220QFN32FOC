/**
  ******************************************************************************
  * @file    system_ys32md220.h
  * @author  YSPRING Application Team
  * @brief   CMSIS Cortex-M0 Device System Source File for YS32MD220 devices.  
  ******************************************************************************
  * @attention
  *
  ******************************************************************************
  */

#ifndef __SYSTEM_YS32MD220_H__
#define __SYSTEM_YS32MD220_H__

/******************************************************************************/
/* Include files                                                              */
/******************************************************************************/
#include <stdint.h>
#ifdef __cplusplus
extern "C"
{
#endif
/******************************************************************************/
/* Global pre-processor symbols/macros ('define')                             */
/******************************************************************************/


/******************************************************************************/
/* Global function prototypes ('extern', definition in C source)              */
/******************************************************************************/
extern uint32_t SystemCoreClock;          /*!< System Clock Frequency (Core Clock) */

extern const uint8_t AHBPrescTable[16];   /*!< AHB prescalers table values */
extern const uint8_t APBPrescTable[8];    /*!< APB prescalers table values */
extern const uint32_t HSIFreqTable[4];    /*!< HSI frequency table values */

extern void SystemInit(void);
extern void SystemCoreClockUpdate(void);

#ifdef __cplusplus
}
#endif

#endif /*__SYSTEM_YS32MD220_H__ */

