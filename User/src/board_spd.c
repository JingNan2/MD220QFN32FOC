/**
  ******************************************************************************
  * @file    board_spd.c
  * @brief   Hall edge -> mech rpm; speed PI -> iq_ref (ref ramp + soft PI).
  ******************************************************************************
  */
#include "board_spd.h"
#include "board_cfg.h"
#include "board_ctx.h"
#include "board_pi.h"

BoardSpd_t g_spd;

static BoardPi_t s_pi_spd;
static uint8_t s_hall_last = 0u;
static uint32_t s_edge_t = 0u;   /* jeoseq tick */
static uint8_t s_have_edge = 0u;
static uint16_t s_tick = 0u;
static int16_t s_iq_slew = 0;
static int16_t s_ref_cmd = 0;    /* ramped reference (not raw Watch step) */
static uint8_t s_rpm_dirty = 0u; /* edge window updated -> rpm recompute in 1ms */

/* 6-edge (one elec rev) dt window: kills Hall placement error + tick jitter */
#define SPD_EDGE_WIN              (6u)
static uint16_t s_dt_buf[SPD_EDGE_WIN];
static uint32_t s_dt_sum = 0u;
static uint8_t s_dt_idx = 0u;
static uint8_t s_dt_cnt = 0u;

/* tick rate = PWM carrier (jeoseq once per PWM) */
#define SPD_TICK_HZ   ((uint32_t)BOARD_PWM_FREQ_KHZ * 1000u)
/* ~300ms no edge */
#define SPD_TIMEOUT_TICKS  ((uint32_t)BOARD_PWM_FREQ_KHZ * 300u)

/* CW: 1-3-2-6-4-5-1 */
static uint8_t Spd_NextCw(uint8_t h)
{
  switch (h)
  {
    case 1u: return 3u;
    case 3u: return 2u;
    case 2u: return 6u;
    case 6u: return 4u;
    case 4u: return 5u;
    case 5u: return 1u;
    default: return 0u;
  }
}

void BoardSpd_Init(void)
{
  /* out_min=-BRAKE: allow regen braking; anti-windup via BoardPi kc */
  BoardPi_Init(&s_pi_spd,
               BOARD_PI_SPD_KP, BOARD_PI_SPD_KI, BOARD_PI_KC,
               BOARD_SPD_IQ_MAX, (int16_t)(-BOARD_SPD_IQ_BRAKE));
  BoardSpd_Reset();
}

static void Spd_ClearDtWin(void)
{
  uint8_t i;
  for (i = 0u; i < SPD_EDGE_WIN; i++)
  {
    s_dt_buf[i] = 0u;
  }
  s_dt_sum = 0u;
  s_dt_idx = 0u;
  s_dt_cnt = 0u;
}

void BoardSpd_Reset(void)
{
  BoardPi_Reset(&s_pi_spd);
  g_spd.spd_fb = 0;
  g_spd.spd_ref = 0;
  g_spd.iq_cmd = 0;
  g_spd.edge_ms = 0u;
  s_hall_last = 0u;
  s_edge_t = 0u;
  s_have_edge = 0u;
  s_tick = 0u;
  s_iq_slew = 0;
  s_ref_cmd = 0;
  s_rpm_dirty = 0u;
  Spd_ClearDtWin();
}

void BoardSpd_Seed(int16_t rpm_fb, int16_t iq0)
{
  if (rpm_fb < 0)
  {
    rpm_fb = (int16_t)(-rpm_fb);
  }
  if (rpm_fb > 4500)
  {
    rpm_fb = 4500;
  }
  if (iq0 < 0)
  {
    iq0 = 0;
  }
  BoardPi_Reset(&s_pi_spd);
  s_pi_spd.sum = ((int32_t)iq0 << 15);
  s_pi_spd.out = iq0;
  g_spd.spd_fb = rpm_fb;
  s_ref_cmd = rpm_fb;
  s_iq_slew = iq0;
  g_spd.iq_cmd = iq0;
  s_tick = 0u;
}

RAM_FN void BoardSpd_OnHallEdge(uint8_t hall_st, uint32_t now_tick)
{
  uint32_t dt;
  uint8_t cw;
  uint8_t ccw;

  if ((hall_st < 1u) || (hall_st > 6u))
  {
    return;
  }

  if (s_have_edge == 0u)
  {
    s_hall_last = hall_st;
    s_edge_t = now_tick;
    s_have_edge = 1u;
    return;
  }

  if (hall_st == s_hall_last)
  {
    return;
  }

  cw = (Spd_NextCw(s_hall_last) == hall_st) ? 1u : 0u;
  ccw = (Spd_NextCw(hall_st) == s_hall_last) ? 1u : 0u;
  if ((cw == 0u) && (ccw == 0u))
  {
    return;
  }

  dt = now_tick - s_edge_t;

  /* need a few PWM periods; reject chatter / absurd speed */
  if ((dt < 4u) || (dt > (SPD_TICK_HZ / 2u)))
  {
    s_hall_last = hall_st;
    s_edge_t = now_tick;
    return;
  }

  /* slide the 6-edge window (partial window during first edges) */
  s_dt_sum -= s_dt_buf[s_dt_idx];
  s_dt_buf[s_dt_idx] = (uint16_t)dt;
  s_dt_sum += dt;
  s_dt_idx++;
  if (s_dt_idx >= SPD_EDGE_WIN)   /* cond-wrap, no div on M0 */
  {
    s_dt_idx = 0u;
  }
  if (s_dt_cnt < SPD_EDGE_WIN)
  {
    s_dt_cnt++;
  }

  s_hall_last = hall_st;
  s_edge_t = now_tick;
  s_rpm_dirty = 1u;   /* rpm math (3 divisions) moved to the 1ms task */
#if (BOARD_PWM_FREQ_KHZ == 8u)
  g_spd.edge_ms = (uint16_t)(dt >> 3);   /* dt*1000/8000 == dt/8 exactly */
#elif (BOARD_PWM_FREQ_KHZ == 16u)
  g_spd.edge_ms = (uint16_t)(dt >> 4);   /* dt*1000/16000 == dt/16 exactly */
#else
  g_spd.edge_ms = (uint16_t)((dt * 1000u) / SPD_TICK_HZ);
#endif
}

/*
 * rpm from the averaged edge period:
 * rpm = 10 * (TICK_HZ / avg_dt) / Pp = 10*TICK_HZ*n / (sum_dt*Pp)
 * Runs in the 1ms SysTick task so the 8kHz ADC ISR never divides here.
 */
static void Spd_UpdateRpm(void)
{
  uint32_t sum;
  uint8_t cnt;
  int32_t rpm;
  int32_t lim;

  if (s_rpm_dirty == 0u)
  {
    return;
  }
  s_rpm_dirty = 0u;
  cnt = s_dt_cnt;
  if ((cnt == 0u) || (s_dt_sum == 0u))
  {
    return;
  }
  /* Low rpm: the 6-edge window spans ~150ms @200rpm and its delay makes
     the speed PI hunt (94<->321 limit cycle). Use only the newest 2 edges
     below the detune threshold; window delay drops to ~50ms. Hall
     placement ripple is absorbed by the EMA + jump clamp downstream. */
  if ((g_spd.spd_fb < (int16_t)BOARD_SPD_DETUNE_RPM) && (cnt >= 2u))
  {
    uint8_t i1 = (s_dt_idx == 0u) ? (uint8_t)(SPD_EDGE_WIN - 1u)
                                  : (uint8_t)(s_dt_idx - 1u);
    uint8_t i2 = (i1 == 0u) ? (uint8_t)(SPD_EDGE_WIN - 1u)
                            : (uint8_t)(i1 - 1u);
    sum = (uint32_t)s_dt_buf[i1] + s_dt_buf[i2];
    cnt = 2u;
  }
  else
  {
    sum = s_dt_sum;
  }

  rpm = (int32_t)((10u * SPD_TICK_HZ * (uint32_t)cnt) /
                  (sum * (uint32_t)BOARD_POLE_PAIRS));
  if ((rpm <= 0) || (rpm > 4500))
  {
    return;
  }
  /* proportional jump clamp: reject glitches, don't drag real transients */
  lim = 100;
  if (g_spd.spd_fb > 800)
  {
    lim = ((int32_t)g_spd.spd_fb) / 4;   /* ±25% */
    if (lim < 60)
    {
      lim = 60;
    }
  }
  if ((g_spd.spd_fb > 80) && (rpm > (int32_t)g_spd.spd_fb + (lim * 2)))
  {
    rpm = (int32_t)g_spd.spd_fb + lim;
  }
  if ((g_spd.spd_fb > 80) && (rpm < (int32_t)g_spd.spd_fb - (lim * 2)))
  {
    rpm = (int32_t)g_spd.spd_fb - lim;
  }
  /* lighter EMA: the 6-edge window already smooths the measurement */
  g_spd.spd_fb = (int16_t)((((int32_t)g_spd.spd_fb * 3) + rpm) / 4);
}

void BoardSpd_On1ms(uint32_t now_ms)
{
  uint32_t now = g_board.jeoseq_count;
  (void)now_ms;

  Spd_UpdateRpm();   /* divisions live here (1ms task), not in the 8kHz ISR */

  if ((s_have_edge != 0u) && ((now - s_edge_t) > SPD_TIMEOUT_TICKS))
  {
    if (g_spd.spd_fb > 5)
    {
      g_spd.spd_fb = (int16_t)((g_spd.spd_fb * 3) / 4);
    }
    else
    {
      g_spd.spd_fb = 0;
      g_spd.edge_ms = 0u;
    }
    /* stale dt entries would read a phantom low rpm after a stall */
    Spd_ClearDtWin();
  }
}

void BoardSpd_BlendFb(int16_t rpm_alt)
{
  if (rpm_alt < 0)
  {
    rpm_alt = (int16_t)(-rpm_alt);
  }
  if (g_spd.spd_fb >= 50)
  {
    return;
  }
  if ((rpm_alt < 50) || (rpm_alt > 3500))
  {
    return;
  }
  g_spd.spd_fb = (int16_t)((((int32_t)g_spd.spd_fb) + (int32_t)rpm_alt) / 2);
}

void BoardSpd_Run(uint8_t enable)
{
  int16_t tgt;
  int16_t d;
  int16_t slew;
  int16_t ref;
  int16_t fb;
  int16_t err;
  int16_t iq_ceil;

  if (enable == 0u)
  {
    BoardPi_Reset(&s_pi_spd);
    g_spd.iq_cmd = 0;
    s_iq_slew = 0;
    s_ref_cmd = 0;
    s_tick = 0u;
    return;
  }

  if (++s_tick < (uint16_t)BOARD_SPD_PERIOD_MS)
  {
    return;
  }
  s_tick = 0u;

  ref = g_spd.spd_ref;
  if (ref < 0)
  {
    ref = 0;
  }

  /* 1) ramp user ref — kills step-to-3000 Iq slam / huge overshoot */
  d = (int16_t)(ref - s_ref_cmd);
  if (d > (int16_t)BOARD_SPD_REF_SLEW)
  {
    d = (int16_t)BOARD_SPD_REF_SLEW;
  }
  if (d < (int16_t)(-BOARD_SPD_REF_SLEW))
  {
    d = (int16_t)(-BOARD_SPD_REF_SLEW);
  }
  s_ref_cmd = (int16_t)(s_ref_cmd + d);

  fb = g_spd.spd_fb;
  if (fb < 0)
  {
    fb = (int16_t)(-fb);
  }
  err = (int16_t)(s_ref_cmd - fb);

  /* low-speed detune: at 200rpm the current overhead vs rotor inertia makes
     the 3000rpm-tuned gains ~15x too hot -> 70% overshoot + stall cycles.
     Quarter both P and I below the detune threshold (Ki keeps zero s.s. err) */
  if (fb < (int16_t)BOARD_SPD_DETUNE_RPM)
  {
    s_pi_spd.kp = (int16_t)(BOARD_PI_SPD_KP / (int16_t)BOARD_SPD_DETUNE_DIV);
    s_pi_spd.ki = (int16_t)(BOARD_PI_SPD_KI / (int16_t)BOARD_SPD_DETUNE_DIV);
  }
  else
  {
    s_pi_spd.kp = BOARD_PI_SPD_KP;
    s_pi_spd.ki = BOARD_PI_SPD_KI;
  }

  /* 2) soft Iq ceiling — gentle taper: MAX @800rpm -> MAX-40 @3200rpm.
        Voltage headroom is fine (uq ~40% duty @3k); don't starve torque */
  {
    int32_t c = (int32_t)BOARD_SPD_IQ_MAX;
    if (fb > 800)
    {
      c = (int32_t)BOARD_SPD_IQ_MAX -
          (((int32_t)fb - 800) * 40) / 2400;
    }
    if (c < 200)
    {
      c = 200;
    }
    if (c > (int32_t)BOARD_SPD_IQ_MAX)
    {
      c = (int32_t)BOARD_SPD_IQ_MAX;
    }
    iq_ceil = (int16_t)c;
  }
  s_pi_spd.out_max = iq_ceil;
  s_pi_spd.in_ref = s_ref_cmd;
  s_pi_spd.in_feb = fb;
  BoardPi_Run(&s_pi_spd);
  tgt = s_pi_spd.out;   /* signed: negative = braking */

  /* 3) torque FF on drive side only — adding it to a braking PI out
        would eat BRAKE headroom (CSV: brake floor -70 instead of -120) */
  if (tgt > 0)
  {
    int16_t ff = (int16_t)(((int32_t)BOARD_SPD_IQ_FF * (int32_t)s_ref_cmd) /
                            3000);
    if (ff < 0)
    {
      ff = 0;
    }
    tgt = (int16_t)(tgt + ff);
  }
  if (tgt > iq_ceil)
  {
    tgt = iq_ceil;
  }
  if (tgt < (int16_t)(-BOARD_SPD_IQ_BRAKE))
  {
    tgt = (int16_t)(-BOARD_SPD_IQ_BRAKE);
  }

  /* 4) Iq slew (symmetric — braking ramps down just as fast) */
  slew = (int16_t)BOARD_SPD_IQ_SLEW;
  if (err < (int16_t)(-80))
  {
    slew = (int16_t)(BOARD_SPD_IQ_SLEW * 3);
  }
  else if (err > 120)
  {
    slew = (int16_t)(BOARD_SPD_IQ_SLEW * 2);
  }

  d = (int16_t)(tgt - s_iq_slew);
  if (d > slew)
  {
    d = slew;
  }
  if (d < (int16_t)(-slew))
  {
    d = (int16_t)(-slew);
  }
  s_iq_slew = (int16_t)(s_iq_slew + d);

  /* 5) symmetric clamp only — no IDLE floor (it pinned iq at 0 for ~0.6s
        after braking while the integrator unwound) */
  if (s_iq_slew < (int16_t)(-BOARD_SPD_IQ_BRAKE))
  {
    s_iq_slew = (int16_t)(-BOARD_SPD_IQ_BRAKE);
  }
  if (s_iq_slew > iq_ceil)
  {
    s_iq_slew = iq_ceil;
  }
  g_spd.iq_cmd = s_iq_slew;
}
