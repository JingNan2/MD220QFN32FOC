#ifndef __BOARD_ADC_H
#define __BOARD_ADC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void BoardAdc_Init(void);
void BoardAdc_IRQHandler(void);
void BoardAdc_CaptureOffset(void);

#ifdef __cplusplus
}
#endif

#endif /* __BOARD_ADC_H */
