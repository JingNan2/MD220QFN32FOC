/**
  ******************************************************************************
  * @file    soft_delay.c
  * @brief   Non-blocking ms delay using g_board.systick_ms
  ******************************************************************************
  */
#include "soft_delay.h"
#include "board_ctx.h"

uint32_t SoftDelay_NowMs(void)
{
  return g_board.systick_ms;
}

void SoftDelay_Start(SoftDelay_t *d, uint32_t period_ms)
{
  if (d == 0)
  {
    return;
  }
  d->start_ms = SoftDelay_NowMs();
  d->period_ms = period_ms;
  d->active = 1u;
}

void SoftDelay_Stop(SoftDelay_t *d)
{
  if (d == 0)
  {
    return;
  }
  d->active = 0u;
  d->period_ms = 0u;
}

uint8_t SoftDelay_IsActive(const SoftDelay_t *d)
{
  if (d == 0)
  {
    return 0u;
  }
  return d->active;
}

uint8_t SoftDelay_IsDone(SoftDelay_t *d)
{
  uint32_t elapsed;

  if ((d == 0) || (d->active == 0u))
  {
    return 0u;
  }

  elapsed = SoftDelay_NowMs() - d->start_ms;
  if (elapsed < d->period_ms)
  {
    return 0u;
  }

  d->active = 0u;
  return 1u;
}

uint32_t SoftDelay_ElapsedMs(const SoftDelay_t *d)
{
  if ((d == 0) || (d->active == 0u))
  {
    return 0u;
  }
  return SoftDelay_NowMs() - d->start_ms;
}

uint32_t SoftDelay_RemainMs(const SoftDelay_t *d)
{
  uint32_t elapsed;

  if ((d == 0) || (d->active == 0u))
  {
    return 0u;
  }
  elapsed = SoftDelay_NowMs() - d->start_ms;
  if (elapsed >= d->period_ms)
  {
    return 0u;
  }
  return d->period_ms - elapsed;
}
