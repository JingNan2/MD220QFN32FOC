/**
  ******************************************************************************
  * @file    ys32md220_opamp.h
  * @author  YSPRING Application Team
  * @version V1.0.1
  * @date    2023.6.15
  * @brief   This file contains all the functions prototypes for the OPAMP 
  *          firmware library.
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __YS32MD220_OPAMP_H
#define __YS32MD220_OPAMP_H

#ifdef __cplusplus
 extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "ys32md220.h"

/** @addtogroup YS32MD220_StdPeriph_Driver
  * @{
  */

/** @addtogroup OPAMP
  * @{
  */

/* Exported types ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/

/** @defgroup OPAMP_Exported_Constants
  * @{
  */

#define OPAMP1                ((uint32_t)0x00000000)
#define OPAMP2                ((uint32_t)0x00000001)
#define IS_OPAMP_ALL_PERIPH(PERIPH) (((PERIPH) == OPAMP1) || \
                                     ((PERIPH) == OPAMP2))														
/**
  * @}
  */

/* Exported macro ------------------------------------------------------------*/
/* Exported functions ------------------------------------------------------- */

/* Activation function ******************************/
void OPAMP_Cmd(uint32_t OPAMPx, FunctionalState NewState);

#ifdef __cplusplus
}
#endif

#endif /* __YS32MD220_OPAMP_H */

/**
  * @}
  */

/**
  * @}
  */

