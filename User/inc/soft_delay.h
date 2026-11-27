/**
  ******************************************************************************
  * @file    soft_delay.h
  * @brief   Non-blocking software delay (ms), based on SysTick 1 ms tick
  *
  * Do NOT use library DelayMS() while FOC runs — it reprograms SysTick.
  ******************************************************************************
  */
#ifndef __SOFT_DELAY_H
#define __SOFT_DELAY_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  uint32_t start_ms;
  uint32_t period_ms;
  uint8_t  active;
} SoftDelay_t;

/* Current 1 ms tick (wrap-safe uint32) */
uint32_t SoftDelay_NowMs(void);

/* Arm timer for period_ms; calling again restarts */
void SoftDelay_Start(SoftDelay_t *d, uint32_t period_ms);

/* Stop / disarm */
void SoftDelay_Stop(SoftDelay_t *d);

/* 1 = still running; 0 = idle or never started */
uint8_t SoftDelay_IsActive(const SoftDelay_t *d);

/*
 * Poll: return 1 when period elapsed (then auto-disarm).
 * Return 0 if not started or not yet done. Non-blocking.
 */
uint8_t SoftDelay_IsDone(SoftDelay_t *d);

/* Elapsed / remaining while active; 0 if inactive */
uint32_t SoftDelay_ElapsedMs(const SoftDelay_t *d);
uint32_t SoftDelay_RemainMs(const SoftDelay_t *d);

#ifdef __cplusplus
}
#endif

#endif /* __SOFT_DELAY_H */
