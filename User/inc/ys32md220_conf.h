/**
  ******************************************************************************
  * @file    ys32md220_conf.h 
  * @author  YSPRING Application Team
  * @version V1.0.1
  * @date    2025.4.27
  * @brief   Library configuration file.
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __YS32MD220_CONF_H
#define __YS32MD220_CONF_H

/* Includes ------------------------------------------------------------------*/
/* Comment the line below to disable peripheral header file inclusion         */
#include "ys32md220_adc.h"
#include "ys32md220_opamp.h"
#include "ys32md220_comp.h"
#include "ys32md220_crc.h"
#include "ys32md220_dbgmcu.h"
#include "ys32md220_dma.h"
#include "ys32md220_exti.h"
#include "ys32md220_flash.h"
#include "ys32md220_gpio.h"
#include "ys32md220_i2c.h"
#include "ys32md220_iwdg.h"
#include "ys32md220_led.h"
#include "ys32md220_lptim.h"
#include "ys32md220_misc.h"
#include "ys32md220_pwr.h"
#include "ys32md220_rcc.h"
#include "ys32md220_rtc.h"
#include "ys32md220_spi.h"
#include "ys32md220_syscfg.h"
#include "ys32md220_tim.h"
#include "ys32md220_uart.h"
#include "ys32md220_vrefbuf.h"
#include "ys32md220_wwdg.h"

/* Exported types ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
/* Uncomment the line below to expanse the "assert_param" macro in the 
   Standard Peripheral Library drivers code */
/* #define USE_FULL_ASSERT    1 */

/* Exported macro ------------------------------------------------------------*/
#ifdef  USE_FULL_ASSERT
  #define assert_param(x) do{ assert((x)> 0u) ; }while(0);
#else
  #define assert_param(expr) ((void)0)
#endif /* USE_FULL_ASSERT */

#endif /* __YS32MD220_CONF_H */
