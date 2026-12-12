/**
  ******************************************************************************
  * @file    board_spd.c
  * @brief   Hall edge -> mechanical rpm; speed PI -> iq command.
  *          Called from app_stage.c: edge timestamp at 16 kHz, rest in 1 ms.
  ******************************************************************************
  */
#include "board_spd.h"
#include "board_cfg.h"
#include "board_ctx.h"
#include "board_pi.h"
#include "board_qmath.h"

BoardSpd_t g_spd;

static BoardPi_t s_speed_pi;
static uint8_t s_last_hall_state = 0u;
static uint32_t s_last_edge_tick = 0u;
static uint8_t s_hall_edge_seen = 0u;
static uint16_t s_speed_tick_ms = 0u;
static int16_t s_iq_slew_cnt = 0;
static int16_t s_ref_ramp_rpm = 0;
static uint8_t s_rpm_dirty = 0u;
static int8_t s_speed_sign = 1;

/* 6-edge (one electrical revolution) dt window: cancels Hall placement error */
#define SPD_EDGE_WINDOW          (6u)
#define SPD_RPM_MAX              (4500)  /* rpm, mechanical */
#define SPD_JUMP_LIM_RPM         (100)
#define SPD_JUMP_LIM_DIV         (4)
#define SPD_JUMP_LIM_MIN_RPM     (60)
#define SPD_JUMP_GATE_RPM        (80)
#define SPD_EMA_OLD_WEIGHT       (3)
#define SPD_EMA_DIV              (4)
#define SPD_TIMEOUT_MIN_RPM      (5)
#define SPD_CEIL_START_RPM       (800)
#define SPD_CEIL_DROP_CNT        (40)    /* counts shed from 800 to 3200 rpm */
#define SPD_CEIL_MIN_CNT         (200)
#define SPD_SLEW_ERR_FAST_RPM    (-80)
#define SPD_SLEW_ERR_MID_RPM     (120)
#define SPD_SLEW_FAST_MULT       (3)
#define SPD_SLEW_MID_MULT        (2)

static uint16_t s_edge_dt_buf[SPD_EDGE_WINDOW];
static uint32_t s_edge_dt_sum = 0u;
static uint8_t s_edge_dt_index = 0u;
static uint8_t s_edge_dt_count = 0u;

/* tick rate = PWM carrier (jeoseq once per PWM) */
#define SPD_TICK_HZ   ((uint32_t)BOARD_PWM_FREQ_KHZ * 1000u)
/* ~300 ms without an edge */
#define SPD_TIMEOUT_TICKS  ((uint32_t)BOARD_PWM_FREQ_KHZ * 300u)
/* rpm = SCALE * cnt * (65536/sum) >> 12; SCALE = 10*TICK_HZ/(16*Pp) */
#define SPD_RPM_SCALE \
  ((uint32_t)((10u * SPD_TICK_HZ) / (16u * BOARD_POLE_PAIRS)))

/* CW sequence: 1-3-2-6-4-5-1 */
RAM_FN static uint8_t Spd_NextCw(uint8_t hall_state)
{
  switch (hall_state)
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
  BoardPi_Init(&s_speed_pi,
               BOARD_PI_SPD_KP, BOARD_PI_SPD_KI, BOARD_PI_KC,
               BOARD_SPD_IQ_MAX, (int16_t)(-BOARD_SPD_IQ_BRAKE));
  BoardSpd_Reset();
}

static void Spd_ClearDtWindow(void)
{
  uint8_t index;

  for (index = 0u; index < SPD_EDGE_WINDOW; index++)
  {
    s_edge_dt_buf[index] = 0u;
  }
  s_edge_dt_sum = 0u;
  s_edge_dt_index = 0u;
  s_edge_dt_count = 0u;
}

void BoardSpd_Reset(void)
{
  BoardPi_Reset(&s_speed_pi);
  g_spd.speed_fb_rpm = 0;
  g_spd.speed_ref_rpm = 0;
  g_spd.iq_cmd_cnt = 0;
  g_spd.edge_period_ms = 0u;
  s_last_hall_state = 0u;
  s_last_edge_tick = 0u;
  s_hall_edge_seen = 0u;
  s_speed_tick_ms = 0u;
  s_iq_slew_cnt = 0;
  s_ref_ramp_rpm = 0;
  s_rpm_dirty = 0u;
  s_speed_sign = 1;
  Spd_ClearDtWindow();
}

void BoardSpd_Seed(int16_t rpm_feedback, int16_t iq_seed)
{
  /* Keep the sign: positive = the direction selected by dir_inv. */
  if (rpm_feedback > SPD_RPM_MAX)
  {
    rpm_feedback = SPD_RPM_MAX;
  }
  else if (rpm_feedback < -SPD_RPM_MAX)
  {
    rpm_feedback = (int16_t)(-SPD_RPM_MAX);
  }
  /* Keep the sign: the seed is a torque/current in the same signed frame. */
  if (iq_seed > (int16_t)BOARD_SPD_IQ_MAX)
  {
    iq_seed = (int16_t)BOARD_SPD_IQ_MAX;
  }
  else if (iq_seed < (int16_t)(-BOARD_SPD_IQ_MAX))
  {
    iq_seed = (int16_t)(-BOARD_SPD_IQ_MAX);
  }
  BoardPi_Reset(&s_speed_pi);
  s_speed_pi.integrator_q15 = ((int32_t)iq_seed << 15);
  s_speed_pi.out = iq_seed;
  g_spd.speed_fb_rpm = rpm_feedback;
  /* Signed: the ramp starts from the measured speed and crosses zero when
     the command direction is reversed. */
  s_ref_ramp_rpm = rpm_feedback;
  /* After a reset the edge period is unknown: seed it from the rpm so the
     Hall-lost timeout does not trip on edge_ms == 0. Do not refresh it on
     every hold-tick seed, or a real stall would stretch its own timeout. */
  if ((g_spd.edge_period_ms == 0u) && (rpm_feedback != 0))
  {
    uint32_t abs_rpm = (rpm_feedback < 0) ? (uint32_t)(-rpm_feedback)
                                          : (uint32_t)rpm_feedback;
    g_spd.edge_period_ms =
        (uint16_t)(10000u / ((uint32_t)BOARD_POLE_PAIRS * abs_rpm));
  }
  s_iq_slew_cnt = iq_seed;
  g_spd.iq_cmd_cnt = iq_seed;
  s_speed_tick_ms = 0u;
}

RAM_FN static uint8_t Spd_IsValidStep(uint8_t previous, uint8_t current)
{
  if ((Spd_NextCw(previous) == current) || (Spd_NextCw(current) == previous))
  {
    return 1u;
  }
  return 0u;
}

RAM_FN static void Spd_PushEdgePeriod(uint32_t dt_ticks)
{
  s_edge_dt_sum -= s_edge_dt_buf[s_edge_dt_index];
  s_edge_dt_buf[s_edge_dt_index] = (uint16_t)dt_ticks;
  s_edge_dt_sum += dt_ticks;
  s_edge_dt_index++;
  if (s_edge_dt_index >= SPD_EDGE_WINDOW)
  {
    s_edge_dt_index = 0u;
  }
  if (s_edge_dt_count < SPD_EDGE_WINDOW)
  {
    s_edge_dt_count++;
  }
}

RAM_FN static void Spd_UpdateEdgePeriodMs(uint32_t dt_ticks)
{
#if (BOARD_PWM_FREQ_KHZ == 8u)
  g_spd.edge_period_ms = (uint16_t)(dt_ticks >> 3);
#elif (BOARD_PWM_FREQ_KHZ == 12u)
  /* /12 without a runtime divide: 21845/2^18 = 1/12 */
  g_spd.edge_period_ms = (uint16_t)((dt_ticks * 21845u) >> 18);
#elif (BOARD_PWM_FREQ_KHZ == 16u)
  g_spd.edge_period_ms = (uint16_t)(dt_ticks >> 4);
#else
  g_spd.edge_period_ms = (uint16_t)((dt_ticks * 1000u) / SPD_TICK_HZ);
#endif
}

RAM_FN void BoardSpd_OnHallEdge(uint8_t hall_state, uint32_t now_tick)
{
  uint32_t dt_ticks;
  uint8_t cw;

  if ((hall_state < 1u) || (hall_state > 6u))
  {
    return;
  }
  if (s_hall_edge_seen == 0u)
  {
    s_last_hall_state = hall_state;
    s_last_edge_tick = now_tick;
    s_hall_edge_seen = 1u;
    return;
  }
  if (hall_state == s_last_hall_state)
  {
    return;
  }
  if (Spd_IsValidStep(s_last_hall_state, hall_state) == 0u)
  {
    return;
  }

  /* CCW Hall sequence is forward for our wiring; CW means the rotor is
     turning against the commanded direction. */
  cw = (Spd_NextCw(s_last_hall_state) == hall_state) ? 1u : 0u;
  s_speed_sign = (cw != 0u) ? -1 : 1;

  dt_ticks = now_tick - s_last_edge_tick;
  if ((dt_ticks < 4u) || (dt_ticks > (SPD_TICK_HZ / 2u)))
  {
    s_last_hall_state = hall_state;
    s_last_edge_tick = now_tick;
    return;
  }

  Spd_PushEdgePeriod(dt_ticks);
  s_last_hall_state = hall_state;
  s_last_edge_tick = now_tick;
  s_rpm_dirty = 1u;
  Spd_UpdateEdgePeriodMs(dt_ticks);
}

static void Spd_SelectWindow(uint32_t *sum_ticks, uint8_t *edge_count)
{
  int16_t feedback_rpm = g_spd.speed_fb_rpm;

  if (feedback_rpm < 0)
  {
    feedback_rpm = (int16_t)(-feedback_rpm);
  }
  if ((feedback_rpm < (int16_t)BOARD_SPD_DETUNE_RPM) &&
      (s_edge_dt_count >= 2u))
  {
    uint8_t newest = (s_edge_dt_index == 0u) ? (uint8_t)(SPD_EDGE_WINDOW - 1u)
                                             : (uint8_t)(s_edge_dt_index - 1u);
    uint8_t older = (newest == 0u) ? (uint8_t)(SPD_EDGE_WINDOW - 1u)
                                   : (uint8_t)(newest - 1u);
    *sum_ticks = (uint32_t)s_edge_dt_buf[newest] + s_edge_dt_buf[older];
    *edge_count = 2u;
  }
  else
  {
    *sum_ticks = s_edge_dt_sum;
    *edge_count = s_edge_dt_count;
  }
}

static int32_t Spd_ClampRpm(int32_t rpm)
{
  int32_t feedback_rpm = g_spd.speed_fb_rpm;
  int32_t limit_rpm;

  if (feedback_rpm < 0)
  {
    feedback_rpm = -feedback_rpm;
  }
  if ((rpm <= 0) || (rpm > SPD_RPM_MAX))
  {
    return 0;
  }
  limit_rpm = SPD_JUMP_LIM_RPM;
  if (feedback_rpm > SPD_CEIL_START_RPM)
  {
    limit_rpm = feedback_rpm / SPD_JUMP_LIM_DIV;
    if (limit_rpm < SPD_JUMP_LIM_MIN_RPM)
    {
      limit_rpm = SPD_JUMP_LIM_MIN_RPM;
    }
  }
  if ((feedback_rpm > SPD_JUMP_GATE_RPM) && (rpm > feedback_rpm + (limit_rpm * 2)))
  {
    rpm = feedback_rpm + limit_rpm;
  }
  if ((feedback_rpm > SPD_JUMP_GATE_RPM) && (rpm < feedback_rpm - (limit_rpm * 2)))
  {
    rpm = feedback_rpm - limit_rpm;
  }
  return rpm;
}

static void Spd_UpdateRpm(void)
{
  uint32_t sum_ticks;
  uint8_t edge_count;
  int32_t rpm;

  if (s_rpm_dirty == 0u)
  {
    return;
  }
  s_rpm_dirty = 0u;
  if ((s_edge_dt_count == 0u) || (s_edge_dt_sum == 0u))
  {
    return;
  }

  Spd_SelectWindow(&sum_ticks, &edge_count);
  if (sum_ticks > 0xFFFFu)
  {
    sum_ticks = 0xFFFFu;
  }
  /* The Q20 reciprocal keeps this free of runtime division. */
  rpm = (int32_t)(((uint32_t)SPD_RPM_SCALE * (uint32_t)edge_count *
                   BoardQ_RecipQ20((uint16_t)sum_ticks)) >> 16);
  rpm = Spd_ClampRpm(rpm);
  if (rpm == 0)
  {
    return;
  }
  if (s_speed_sign < 0)
  {
    rpm = -rpm;
  }
  g_spd.speed_fb_rpm = (int16_t)((((int32_t)g_spd.speed_fb_rpm * SPD_EMA_OLD_WEIGHT) +
                                  rpm) / SPD_EMA_DIV);
}

void BoardSpd_On1ms(void)
{
  uint32_t now_tick = g_board.jeoseq_count;

  Spd_UpdateRpm();

  if ((s_hall_edge_seen != 0u) &&
      ((now_tick - s_last_edge_tick) > SPD_TIMEOUT_TICKS))
  {
    int16_t speed_abs = g_spd.speed_fb_rpm;

    if (speed_abs < 0)
    {
      speed_abs = (int16_t)(-speed_abs);
    }
    if (speed_abs > SPD_TIMEOUT_MIN_RPM)
    {
      g_spd.speed_fb_rpm = (int16_t)((g_spd.speed_fb_rpm * SPD_EMA_OLD_WEIGHT) /
                                     SPD_EMA_DIV);
    }
    else
    {
      g_spd.speed_fb_rpm = 0;
      g_spd.edge_period_ms = 0u;
    }
    /* Stale dt entries would read a phantom low rpm after a stall. */
    Spd_ClearDtWindow();
  }
}

static int16_t Spd_RampRef(int16_t target_rpm)
{
  int16_t delta_rpm;
  int16_t slew;

  /* Descending (including a stop command) uses the faster stop ramp:
     braking must not wait for the slow acceleration slope. Ascending keeps
     the gentle BOARD_SPD_REF_SLEW so the current loop is not shocked. */
  if (target_rpm < s_ref_ramp_rpm)
  {
    slew = (int16_t)BOARD_SPD_STOP_SLEW;
  }
  else
  {
    slew = (int16_t)BOARD_SPD_REF_SLEW;
  }

  delta_rpm = (int16_t)(target_rpm - s_ref_ramp_rpm);
  if (delta_rpm > slew)
  {
    delta_rpm = slew;
  }
  if (delta_rpm < (int16_t)(-slew))
  {
    delta_rpm = (int16_t)(-slew);
  }
  s_ref_ramp_rpm = (int16_t)(s_ref_ramp_rpm + delta_rpm);
  return s_ref_ramp_rpm;
}

static void Spd_SetDetuneGains(int16_t feedback_rpm)
{
  if (feedback_rpm < 0)
  {
    feedback_rpm = (int16_t)(-feedback_rpm);
  }
  if (feedback_rpm < (int16_t)BOARD_SPD_DETUNE_RPM)
  {
    s_speed_pi.kp_q15 = (int16_t)(BOARD_PI_SPD_KP / (int16_t)BOARD_SPD_DETUNE_DIV);
    s_speed_pi.ki_q15 = (int16_t)(BOARD_PI_SPD_KI / (int16_t)BOARD_SPD_DETUNE_DIV);
  }
  else
  {
    s_speed_pi.kp_q15 = BOARD_PI_SPD_KP;
    s_speed_pi.ki_q15 = BOARD_PI_SPD_KI;
  }
}

static int16_t Spd_IqCeiling(int16_t feedback_rpm)
{
  int32_t ceiling_cnt = (int32_t)BOARD_SPD_IQ_MAX;

  if (feedback_rpm < 0)
  {
    feedback_rpm = (int16_t)(-feedback_rpm);
  }
  if (feedback_rpm > SPD_CEIL_START_RPM)
  {
    /* /2400 == *3495>>23; AC5 does not fold constant division itself */
    ceiling_cnt = (int32_t)BOARD_SPD_IQ_MAX -
                  (((((int32_t)feedback_rpm - SPD_CEIL_START_RPM) * SPD_CEIL_DROP_CNT) *
                    3495) >> 23);
  }
  if (ceiling_cnt < SPD_CEIL_MIN_CNT)
  {
    ceiling_cnt = SPD_CEIL_MIN_CNT;
  }
  if (ceiling_cnt > (int32_t)BOARD_SPD_IQ_MAX)
  {
    ceiling_cnt = (int32_t)BOARD_SPD_IQ_MAX;
  }
  return (int16_t)ceiling_cnt;
}

static int16_t Spd_AddFeedForward(int16_t target_iq, int16_t reference_rpm)
{
  int16_t feed_forward_cnt;
  int16_t ref_abs = reference_rpm;

  if (ref_abs < 0)
  {
    ref_abs = (int16_t)(-ref_abs);
  }
  if ((target_iq == 0) || (ref_abs == 0))
  {
    return target_iq;
  }
  /* /3000 == *2796>>23; AC5 does not fold constant division itself */
  feed_forward_cnt = (int16_t)((((int32_t)BOARD_SPD_IQ_FF * (int32_t)ref_abs) *
                                2796) >> 23);
  if (reference_rpm < 0)
  {
    feed_forward_cnt = (int16_t)(-feed_forward_cnt);
  }
  /* Only add while driving; never against a braking command. */
  if (((target_iq > 0) && (feed_forward_cnt > 0)) ||
      ((target_iq < 0) && (feed_forward_cnt < 0)))
  {
    target_iq = (int16_t)(target_iq + feed_forward_cnt);
  }
  return target_iq;
}

static int16_t Spd_SlewIq(int16_t target_iq, int16_t err_rpm)
{
  int16_t slew_cnt = (int16_t)BOARD_SPD_IQ_SLEW;
  int16_t delta_cnt;

  if (err_rpm < SPD_SLEW_ERR_FAST_RPM)
  {
    slew_cnt = (int16_t)(BOARD_SPD_IQ_SLEW * SPD_SLEW_FAST_MULT);
  }
  else if (err_rpm > SPD_SLEW_ERR_MID_RPM)
  {
    slew_cnt = (int16_t)(BOARD_SPD_IQ_SLEW * SPD_SLEW_MID_MULT);
  }

  delta_cnt = (int16_t)(target_iq - s_iq_slew_cnt);
  if (delta_cnt > slew_cnt)
  {
    delta_cnt = slew_cnt;
  }
  if (delta_cnt < (int16_t)(-slew_cnt))
  {
    delta_cnt = (int16_t)(-slew_cnt);
  }
  s_iq_slew_cnt = (int16_t)(s_iq_slew_cnt + delta_cnt);
  return s_iq_slew_cnt;
}

/* Drive torque is capped by iq_ceiling; regen torque (opposite the reference)
   by BOARD_SPD_IQ_BRAKE. Mirrored when the reference is negative (reverse). */
static void Spd_GetOutLimits(int16_t ref_rpm, int16_t iq_ceiling,
                             int16_t *out_max, int16_t *out_min)
{
  if (ref_rpm < 0)
  {
    *out_max = (int16_t)BOARD_SPD_IQ_BRAKE;
    *out_min = (int16_t)(-iq_ceiling);
  }
  else
  {
    *out_max = iq_ceiling;
    *out_min = (int16_t)(-BOARD_SPD_IQ_BRAKE);
  }
}

static int16_t Spd_ComputeTargetIq(int16_t ref_rpm, int16_t feedback_rpm,
                                   int16_t iq_ceiling)
{
  int16_t target_iq;
  int16_t out_max;
  int16_t out_min;

  Spd_GetOutLimits(ref_rpm, iq_ceiling, &out_max, &out_min);
  Spd_SetDetuneGains(feedback_rpm);
  s_speed_pi.out_max = out_max;
  s_speed_pi.out_min = out_min;
  s_speed_pi.in_ref = ref_rpm;
  s_speed_pi.in_feb = feedback_rpm;
  BoardPi_Run(&s_speed_pi);

  target_iq = s_speed_pi.out;
  target_iq = Spd_AddFeedForward(target_iq, ref_rpm);
  if (target_iq > out_max)
  {
    target_iq = out_max;
  }
  if (target_iq < out_min)
  {
    target_iq = out_min;
  }
  return target_iq;
}

static void Spd_Disable(void)
{
  BoardPi_Reset(&s_speed_pi);
  g_spd.iq_cmd_cnt = 0;
  s_iq_slew_cnt = 0;
  s_ref_ramp_rpm = 0;
  s_speed_tick_ms = 0u;
}

static int16_t Spd_ClampOutput(int16_t target_iq, int16_t iq_ceiling,
                               int16_t ref_rpm)
{
  int16_t out_max;
  int16_t out_min;

  Spd_GetOutLimits(ref_rpm, iq_ceiling, &out_max, &out_min);
  if (target_iq < out_min)
  {
    target_iq = out_min;
  }
  if (target_iq > out_max)
  {
    target_iq = out_max;
  }
  return target_iq;
}

void BoardSpd_Run(uint8_t enable)
{
  int16_t ref_rpm;
  int16_t feedback_rpm;
  int16_t err_rpm;
  int16_t iq_ceiling;
  int16_t target_iq;

  if (enable == 0u)
  {
    Spd_Disable();
    return;
  }

  if (++s_speed_tick_ms < (uint16_t)BOARD_SPD_PERIOD_MS)
  {
    return;
  }
  s_speed_tick_ms = 0u;

  ref_rpm = Spd_RampRef(g_spd.speed_ref_rpm);
  feedback_rpm = g_spd.speed_fb_rpm;
  err_rpm = (int16_t)(ref_rpm - feedback_rpm);

  iq_ceiling = Spd_IqCeiling(feedback_rpm);
  target_iq = Spd_ComputeTargetIq(ref_rpm, feedback_rpm, iq_ceiling);
  target_iq = Spd_SlewIq(target_iq, err_rpm);
  g_spd.iq_cmd_cnt = Spd_ClampOutput(target_iq, iq_ceiling, ref_rpm);
}
