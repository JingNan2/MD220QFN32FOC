#ifndef __APP_STAGE_H
#define __APP_STAGE_H

#include <stdint.h>
#include "board_cfg.h"

#ifdef __cplusplus
extern "C" {
#endif

void AppStage_Init(void);
void AppStage_On1ms(void);
void AppStage_OnPwmTick(void);
void AppStage_Loop(void);
uint8_t AppStage_GetStep(void);
uint16_t AppStage_GetAngle(void);
uint8_t AppStage_GetDirInv(void);
uint8_t AppStage_GetLead(void);
int16_t AppStage_GetSpdFb(void);
int16_t AppStage_GetSpdRef(void);
uint8_t AppStage_GetLock(void); /* 1=Hall closed-loop FOC */
uint8_t AppStage_GetSpdEn(void);
uint8_t AppStage_GetOl(void);

#ifdef __cplusplus
}
#endif

#endif
