/**
  ******************************************************************************
  * @file    app_stage.c
  * @brief   Hall sensored FOC: I-f start -> Hall Park + current/speed loop.
  *          Called from ADC ISR (PWM tick) and the main loop (1 ms tasks).
  *          Watch: run_req, spd_ref, hall_compensation, hall_adv_deg10,
  *          g_il.ud_q15. No SMO in this project.
  ******************************************************************************
  */
#include "app_stage.h"
#include "board_ctx.h"
#include "board_pwm.h"
#include "board_adc.h"
#include "board_comp.h"
#include "board_hall.h"
#include "board_svm.h"
#include "board_il.h"
#include "board_spd.h"
#include "board_cfg.h"
#include "board_isrtim.h"
#include "board_qmath.h"
#include "ys32md220.h"

/* Watch */
volatile uint8_t  run_req = 1u;
volatile uint8_t  stop_reason = 0u; /* 1=soft OC, 2=OCP retry, 3=OVP, 4=LVP, 5=stall, 6=OCP latched, 7=zero speed */
volatile int16_t  stop_ioc = 0;   /* max |phase current| at soft-OC trip */
volatile uint8_t  stop_iph = 0u;  /* 0=U, 1=V, 2=W */
volatile uint8_t  fault_code = (uint8_t)FAULT_NONE;
volatile uint16_t fault_flags = 0u;
volatile uint8_t  udc_fault = 0u;   /* 0=none, 1=OVP, 2=LVP */

static void AppFault_Report(FaultCode_t code)
{
  fault_code = (uint8_t)code;
  if ((uint8_t)code < 16u)
  {
    fault_flags |= (uint16_t)(1u << (uint8_t)code);
  }
}
volatile uint8_t  spd_en = BOARD_SPD_EN_DEFAULT;
volatile int16_t  spd_ref = (int16_t)BOARD_SPD_REF_DEFAULT;
volatile int16_t  iq_ref = (int16_t)BOARD_IQ_REF_DEFAULT;
volatile uint8_t  dir_inv = 0u;
/* 霍尔零点偏移（唯一偏移，Q16 角度计数）：先强拖粗调，再闭环正反向 ud≈0 细调 */
volatile int16_t  hall_compensation = (int16_t)MOTOR_HALL_COMPENSATION;
/* Continuous phase advance in 0.1 deg units (Watch tuning, 0..90). */
volatile int16_t  hall_adv_deg10 = (int16_t)BOARD_HALL_ADV_DEG10_DEFAULT;
volatile uint8_t  soft_oc = 0u;
volatile uint8_t  foc_lock = 0u; /* 1 = Hall closed-loop FOC (Watch/UART) */

/* Calibration observability (only refreshed in APP_STATE_CAL). */
volatile uint8_t  angle_mode = (uint8_t)MOTOR_CAL_MODE_EN;
volatile int16_t  cal_rpm = (int16_t)MOTOR_CAL_RPM;
volatile uint8_t  cal_result = 0u;
volatile uint16_t cal_ms = 0u;
volatile uint16_t cal_sim_angle_q16 = 0u;
volatile uint16_t cal_hall_angle_q16 = 0u;
volatile int16_t  cal_angle_diff_q16 = 0;
volatile int16_t  cal_edge_diff_q16 = 0;
volatile int16_t  cal_zero_coarse_q16 = 0;
volatile int8_t   cal_hall_dir = 0;
volatile uint16_t cal_hall_edges = 0u;
volatile int16_t  cal_iq_ref = 0;
volatile uint8_t  cal_dir_mismatch = 0u;

/* Normal-mode angle observability (updated every PWM tick). */
volatile uint16_t dbg_angle_q16 = 0u;
volatile uint16_t dbg_hall_raw_q16 = 0u;
volatile uint16_t dbg_hall_angle_q16 = 0u;

#define CAL_RES_RUNNING      (0u)
#define CAL_RES_TIMEOUT      (1u)
#define CAL_RES_EDGE_TIMEOUT (2u)
#define CAL_RES_DIR_MISMATCH (3u)
#define CAL_RES_FAULT        (4u)
#define CAL_RES_STOPPED      (5u)

/* State machine: one active state, switch in App1ms_ServiceState. */
typedef enum
{
  APP_STATE_IDLE = 0,
  APP_STATE_IF_RUN,
  APP_STATE_HALL_LOCK,
  APP_STATE_CAL          /* open-loop simulated angle Iq drag, Hall observe only */
} AppState_t;

static AppState_t s_state = APP_STATE_IDLE;

static uint8_t  s_run_last = 0u;
#if (BOARD_S1_SOFT_OC_ENABLE != 0)
static uint8_t  s_oc_hit = 0u;
#endif
static uint8_t  s_udc_ov_ms = 0u;
static uint8_t  s_udc_lv_ms = 0u;
#if (MOTOR_UDC_AUTO_RESTART != 0)
static uint8_t  s_udc_was_run = 0u;
#endif
static uint16_t s_udc_rec_ms = 0u;
static uint8_t  s_step = 0u;
static uint16_t s_angle_q16 = 0u;
static uint16_t s_hall_angle_q16 = 0u;
static uint16_t s_drop_ms = 0u;
static uint8_t  s_stall_cnt = 0u;
static uint16_t s_stall_ok_ms = 0u;
static uint16_t s_lock_stable_ms = 0u;
static uint16_t s_if_run_ms = 0u;
static uint16_t s_hall_base_q16 = 0u;
static uint32_t s_hall_edge_tick = 0u;
static uint32_t s_edge_period_ticks = 320u;
static uint16_t s_prev_period_ticks = 0u;
static uint16_t s_advance_q16 = 0u;
static int16_t s_advance_acc_q16 = 0;
static int8_t  s_interp_sign = 1;
static uint8_t  s_advance_dirty = 0u;
static volatile int16_t s_phase_adv_q16 = 0; /* speed-dependent advance, Q16 */
#if (BOARD_ISR_STATS_ENABLE != 0)
static uint16_t s_cal_t0 = 0u;
static uint32_t s_cal_j0 = 0u;
#endif
static uint8_t  s_step_last = 0xFFu;
static uint8_t  s_hall_state_last = 0xFFu;
static uint8_t  s_hall_invalid = 0u;
volatile uint16_t g_dbg_hall_lost_ms = 0u; /* 1ms Hall timeout confirm counter */
volatile uint16_t g_hall_lost_flt_cnt = 0u;  /* Hall timeout episodes absorbed without unlock */
static uint8_t  s_ol_motion = 0u;
static uint16_t s_motion_ms = 0u;
static int16_t  s_hfb_filtered = 0;
static int16_t  s_ol_cmd_rpm = 0;
static uint16_t s_ol_slew_div = 0u;
static uint16_t s_lock_hold_ms = 0u;
static int16_t  s_lock_hold_iq = 0;
static int16_t  s_cl_offset_q16 = 0;
static uint8_t  s_cl_offset_need = 0u;
static uint16_t s_fault_ms = 0u;
static uint8_t  s_fault_retry = 0u;
static uint16_t s_fault_ok_ms = 0u;
/* Soft stop: keep PWM on and ramp Id/Iq to zero before dropping MOE, so the
   phase currents decay as a shrinking sine instead of vanishing instantly. */
static uint8_t  s_stop_ramp_active = 0u;
static uint16_t s_stop_ramp_ms = 0u;
static int16_t  s_stop_id0 = 0;
static int16_t  s_stop_iq0 = 0;
#if (BOARD_IF_USE_ID != 0)
static uint16_t s_handoff_ms = 0u;
static int16_t  s_handoff_id = 0;
static int16_t  s_handoff_iq = 0;
static int16_t  s_handoff_iq_max = 0;
#endif

/* Precomputed open-loop angle increment, Q16 * 256 per PWM tick. */
static volatile int32_t  s_ol_step_q8 = 0;
static int32_t  s_ol_phase_acc = 0;
static uint16_t s_hall_raw_q16 = 0u;

/* Calibration mode state. */
static uint8_t  s_cal_latched = 0u;
static volatile int32_t  s_cal_step_q8 = 0;
static int32_t  s_cal_phase_acc = 0;
static uint16_t s_cal_ms = 0u;
static volatile uint32_t s_cal_last_edge_tick = 0u;
static uint8_t  s_cal_step_last = 0xFFu;
static uint8_t  s_cal_mismatch_cnt = 0u;
static uint8_t  s_cal_edge_flag = 0u;
static volatile uint8_t s_cal_stop_req = 0u;
static volatile uint8_t s_cal_stop_code = 0u;

#define HALL_SLOPE_MIN_TICKS (4u)
#define HALL_SLOPE_MAX_TICKS (64u)

/* DEG60_Q16 / period_ticks for 4..64 ticks. At a Hall edge the new sector
   starts with the correct slope immediately; the 1 ms Q20 reciprocal is
   only needed at low speed / first edge. */
static const uint16_t s_hall_slope_q16[61] = {
  2730u, 2184u, 1820u, 1560u, 1365u, 1213u, 1092u, 993u, 910u, 840u,
  780u, 728u, 682u, 642u, 606u, 574u, 546u, 520u, 496u, 474u,
  455u, 436u, 420u, 404u, 390u, 376u, 364u, 352u, 341u, 331u,
  321u, 312u, 303u, 295u, 287u, 280u, 273u, 266u, 260u, 254u,
  248u, 242u, 237u, 232u, 227u, 222u, 218u, 214u, 210u, 206u,
  202u, 198u, 195u, 191u, 188u, 185u, 182u, 179u, 176u, 173u,
  170u
};

#define DEG60_Q16   (10923u)
#define DEG90_Q16   (16384u)
#define ANGLE_SNAP_Q16      (12000) /* ~66 deg: larger offsets snap to Hall */
#define CL_OFFSET_RAMP_Q16  (164)   /* Q16 counts per 1 ms */
#define FAULT_RECOVER_MS     (80u)
#define FAULT_RETRY_MAX      (5u)
#define FAULT_OK_RESET_MS    (1000u)
#define RE_LOCK_MIN_RPM      (400u)
#define RE_LOCK_HOLD_IQ      (120)
#define RE_LOCK_HOLD_MS      (250u)
#define START_IQ_MIN         (80)
#define LOW_SPEED_IQ_KICK    (80)

/* Frozen-Hall detection: a legal Hall state with no edge. Timeout scales
   with the last edge period, with a floor for the integer-ms round-off. */
#define HALL_LOST_MIN_RPM    (50u)
#define HALL_LOST_MULT       (6u)
#define HALL_LOST_MIN_TIMEOUT_MS (18u)  /* min edge-gap timeout window (ms) */
#define HALL_LOST_CONFIRM_MS     (20u)  /* raw timeout must persist this many 1ms ticks */

RAM_FN static void AppState_Set(AppState_t new_state)
{
  s_state = new_state;
  foc_lock = (new_state == APP_STATE_HALL_LOCK) ? 1u : 0u;
  if (new_state != APP_STATE_HALL_LOCK)
  {
    s_phase_adv_q16 = 0;
    g_dbg_hall_lost_ms = 0u;
  }
}

RAM_FN static uint8_t S3_HallToStep(uint8_t hall_state)
{
  if ((hall_state < 1u) || (hall_state > 6u))
  {
    return 0u;
  }
  /* The Hall sector angle is direction-independent: the same physical sector
     maps to the same step going either way. Reverse is done with signed
     speed/iq, not by mirroring the map. */
  return BoardHall_GetStep(hall_state);
}

/* Edge/interp helper: only runs on a Hall edge, so Flash execution is fine
   (frees RAMCODE1 for the per-tick current loop). */
RAM_HOT static uint16_t S3_StepToDAxis(uint8_t step)
{
  uint16_t base;

  if (step >= 6u)
  {
    step = (uint8_t)(step - 6u);
  }
  base = (uint16_t)((uint16_t)step * DEG60_Q16);
#if (BOARD_HALL_SECTOR_COMP_EN != 0)
  /* Learned Hall placement: shift the sector start to its real angle. */
  base = (uint16_t)(base + hall_step_ofs_q16[step]);
#endif
  return base;
}

static void S3_StopSafe(void)
{
  BoardPwm_MoeEnable(DISABLE);
#if (BOARD_S1_SOFT_OC_ENABLE != 0)
  s_oc_hit = 0u;
#endif
  s_stop_ramp_active = 0u;
  s_stop_ramp_ms = 0u;
  s_drop_ms = 0u;
  s_fault_ms = 0u;
  if ((s_state == APP_STATE_CAL) && (cal_result == CAL_RES_RUNNING))
  {
    cal_result = CAL_RES_STOPPED;
  }
  cal_iq_ref = 0;
  s_cal_latched = 0u;
  AppState_Set(APP_STATE_IDLE);
  BoardIl_Reset();
  BoardSpd_Reset();
  BoardPwm_SetTestMidDuty();
  BoardPwm_EnableAll();
  BoardPwm_BreakEnable();
}
//Hall 角度插值斜率 计算
/* Raw D-axis Hall angle: no hall_compensation, no speed-dependent advance.
   Caller adds hall_compensation + phase advance for closed-loop control, or uses the
   raw value directly for calibration observation. */
RAM_HOT static uint16_t HallAngInterpRaw(uint8_t step)
{
  uint16_t base;
  uint32_t now;
  uint8_t slope_ready;

  now = g_board.jeoseq_count;
  if (step != s_step_last)
  {
    base = S3_StepToDAxis(step);
    slope_ready = 0u;
    if (s_step_last != 0xFFu)
    {
      uint32_t period_ticks = now - s_hall_edge_tick;
      /* 4-tick floor matches BoardSpd_OnHallEdge. The old 48-tick floor
         froze the step above ~1667 rpm at 16 kHz: at 3000 rpm the true
         period is ~27 ticks, so the angle covered only ~34 deg of the
         60 deg sector and jumped the rest at every Hall edge. */
      if ((period_ticks >= 4u) && (period_ticks < 8000u))
      {
        s_edge_period_ticks = period_ticks;
        if ((period_ticks >= HALL_SLOPE_MIN_TICKS) &&
            (period_ticks <= HALL_SLOPE_MAX_TICKS))
        {
          uint32_t period_avg = period_ticks;

          /* 2-period average cuts the +-1 tick Hall quantization without
             adding the old 1 ms slope-update lag. */
          if ((s_prev_period_ticks >= HALL_SLOPE_MIN_TICKS) &&
              (s_prev_period_ticks <= HALL_SLOPE_MAX_TICKS))
          {
            period_avg = ((uint32_t)s_prev_period_ticks + period_ticks) >> 1;
          }
          s_prev_period_ticks = (uint16_t)period_ticks;
          s_advance_q16 = s_hall_slope_q16[
              (uint16_t)(period_avg - HALL_SLOPE_MIN_TICKS)];
#if (BOARD_HALL_SECTOR_COMP_EN != 0)
          /* Sweep the real sector width instead of a fixed 60 deg. */
          s_advance_q16 = (uint16_t)(((uint32_t)s_advance_q16 *
                                      hall_step_scale_q8[step]) >> 8);
#endif
          slope_ready = 1u;
        }
        else
        {
          s_prev_period_ticks = 0u;
        }
      }
      else
      {
        s_prev_period_ticks = 0u;
      }
    }
    /* High speed: the table slope is valid for this sector immediately.
       Low speed / first edge: defer to the 1 ms Q20 reciprocal. */
    /* Hall sector angle is direction-independent; interpolate in the
       direction the rotor is actually turning (step +1 = forward). */
    if (s_step_last != 0xFFu)
    {
      uint8_t next = (uint8_t)(s_step_last + 1u);
      uint8_t prev = (uint8_t)(s_step_last + 5u);

      if (next >= 6u)
      {
        next = (uint8_t)(next - 6u);
      }
      if (prev >= 6u)
      {
        prev = (uint8_t)(prev - 6u);
      }
      if (step == next)
      {
        s_interp_sign = 1;
      }
      else if (step == prev)
      {
        s_interp_sign = -1;
      }
    }
    else
    {
      s_interp_sign = (dir_inv != 0u) ? -1 : 1;
    }
    s_advance_dirty = (slope_ready != 0u) ? 0u : 1u;
    s_advance_acc_q16 = 0;
    s_step_last = step;
    s_hall_base_q16 = base;
    s_hall_edge_tick = now;
    return base;
  }

  s_advance_acc_q16 = (int16_t)(s_advance_acc_q16 +
                                (int16_t)(s_interp_sign *
                                          (int16_t)s_advance_q16));
  if (s_advance_acc_q16 > (int16_t)(DEG60_Q16 - 64u))
  {
    s_advance_acc_q16 = (int16_t)(DEG60_Q16 - 64u);
  }
  else if (s_advance_acc_q16 < (int16_t)(-(int16_t)(DEG60_Q16 - 64u)))
  {
    s_advance_acc_q16 = (int16_t)(-(int16_t)(DEG60_Q16 - 64u));
  }
  return (uint16_t)(s_hall_base_q16 + (uint16_t)s_advance_acc_q16);
}

static int16_t S5_HoldCurrent(void)
{
  int16_t hold_iq;
  int32_t hold_cap;

  /* Cap the hold current by the target: full PULL_IQ for LOCK_HOLD_MS
     overshoots a 200 rpm target by ~70% and causes hunt/stall cycles. */
  /* /3000 == *2796>>23; AC5 does not fold constant division itself */
  hold_cap = (((int32_t)BOARD_S4_OL_PULL_IQ * (int32_t)spd_ref) * 2796) >> 23;
  if (hold_cap < START_IQ_MIN)
  {
    hold_cap = START_IQ_MIN;
  }
#if (BOARD_IF_USE_ID != 0)
  /* A-mode: I-f is pure Id, so g_il.iq_ref is 0. Seed from the target cap. */
  hold_iq = (int16_t)hold_cap;
#else
  hold_iq = g_il.iq_ref;
  if (hold_iq < 0)
  {
    hold_iq = (int16_t)(-hold_iq);
  }
  if (hold_iq > (int16_t)hold_cap)
  {
    hold_iq = (int16_t)hold_cap;
  }
  if (hold_iq < START_IQ_MIN)
  {
    hold_iq = START_IQ_MIN;
  }
#endif
  /* Positive iq drives the forward direction only; reverse needs -iq. */
  if (dir_inv != 0u)
  {
    hold_iq = (int16_t)(-hold_iq);
  }
  return hold_iq;
}

static void S5_LockSnap(void)
{
  int16_t seed_rpm;
  int16_t speed_abs;
  int16_t hold_iq;

  AppState_Set(APP_STATE_HALL_LOCK);
  /* Current fault is cleared on a successful re-lock; fault_flags keeps
     the history so a recovered event is still visible. */
  fault_code = (uint8_t)FAULT_NONE;
  s_lock_stable_ms = 0u;
  s_drop_ms = 0u;

  seed_rpm = g_spd.speed_fb_rpm;
  speed_abs = seed_rpm;
  if (speed_abs < 0)
  {
    speed_abs = (int16_t)(-speed_abs);
  }
  if ((speed_abs < 50) || (speed_abs > 4500))
  {
    speed_abs = s_ol_cmd_rpm;
    seed_rpm = (dir_inv != 0u) ? (int16_t)(-speed_abs) : speed_abs;
  }
  if ((speed_abs < 50) || (speed_abs > 4500))
  {
    speed_abs = (int16_t)BOARD_S5_OL_HANDOFF_RPM;
    seed_rpm = (dir_inv != 0u) ? (int16_t)(-speed_abs) : speed_abs;
  }

  hold_iq = S5_HoldCurrent();
#if (BOARD_IF_USE_ID != 0)
  s_handoff_ms = 0u;
  s_handoff_id = (int16_t)BOARD_S4_OL_PULL_IQ;
  s_handoff_iq = 0;
  s_handoff_iq_max = hold_iq;
#endif
  BoardSpd_Seed(seed_rpm, hold_iq);
  g_spd.speed_ref_rpm = (dir_inv != 0u) ? (int16_t)(-spd_ref) : spd_ref;
  s_lock_hold_iq = hold_iq;
  s_lock_hold_ms = (uint16_t)BOARD_S5_LOCK_HOLD_MS;
  s_cl_offset_need = 1u;
  s_step_last = 0xFFu;
  s_interp_sign = (dir_inv != 0u) ? -1 : 1;
  s_advance_acc_q16 = 0;
  g_board.isr_ovf = 0u;
}

static void S5_UnlockToOl(void)
{
  AppState_Set(APP_STATE_IF_RUN);
  s_if_run_ms = 0u;
  s_ol_motion = 0u;
  s_motion_ms = 0u;
  s_lock_stable_ms = 0u;
  s_drop_ms = 0u;
  BoardIl_Reset();
  BoardSpd_Reset();
  BoardPwm_EnableAll();
}

static uint8_t S5_HallLost(int16_t speed_abs)
{
  uint32_t now;
  uint32_t last;
  uint32_t timeout_ticks;
  uint16_t edge_ms;

  if (speed_abs < (int16_t)HALL_LOST_MIN_RPM)
  {
    return 0u;
  }
  edge_ms = g_spd.edge_period_ms;
  if (edge_ms == 0u)
  {
    /* edge_period_ms is (dt_ticks >> 4): a 0.25..0.94 ms Hall bounce ALSO
       yields 0 ms. Never treat edge_ms==0 alone as a stall; judge purely by
       real elapsed PWM ticks since the last accepted Hall edge below. */
    edge_ms = 1u;
  }
  timeout_ticks = (uint32_t)edge_ms * (uint32_t)BOARD_PWM_FREQ_KHZ *
                  (uint32_t)HALL_LOST_MULT;
  if (timeout_ticks < (uint32_t)(HALL_LOST_MIN_TIMEOUT_MS * BOARD_PWM_FREQ_KHZ))
  {
    timeout_ticks = (uint32_t)(HALL_LOST_MIN_TIMEOUT_MS * BOARD_PWM_FREQ_KHZ);
  }
  /* Read hall_last_edge_tick BEFORE jeoseq_count into a local. This function
     runs in the 1ms main-loop context while BoardHall_Poll (PWM ISR) updates
     hall_last_edge_tick. Reading now first and hall_last_edge_tick second let
     an ISR edge in between make (now - last) underflow to ~4e9 and fire a
     bogus 1-tick HallLost on a perfectly healthy Hall edge. */
  last = hall_last_edge_tick;
  now = g_board.jeoseq_count;
  if ((now - last) > timeout_ticks)
  {
    return 1u;
  }
  return 0u;
}

static void S5_ServiceLocked(void)
{
  int16_t speed_abs;

  /* spd_ref=0 means "stop": the rotor is decelerating on purpose, Hall
     edges get sparse and the speed feedback lags. Do not treat that as a
     lost Hall, otherwise the state machine bounces back to I-f and the
     motor restarts itself (visible as repeated start/stop + 0x03). */
  if (spd_ref <= 0)
  {
    g_dbg_hall_lost_ms = 0u;
    return;
  }

  speed_abs = g_spd.speed_fb_rpm;
  if (speed_abs < 0)
  {
    speed_abs = (int16_t)(-speed_abs);
  }
  if (S5_HallLost(speed_abs) != 0u)
  {
    /* Require persistence: a brief Hall hiccup that produces an edge within
       HALL_LOST_CONFIRM_MS resets the counter and never unlocks to I-f. */
    if (g_dbg_hall_lost_ms < 0xFFFFu)
    {
      g_dbg_hall_lost_ms++;
    }
    if (g_dbg_hall_lost_ms < HALL_LOST_CONFIRM_MS)
    {
      return;
    }
    g_dbg_hall_lost_ms = 0u;
    /* Hall froze at a legal state: the interpolated angle camps on the last
       sector. Drop to I-f and keep hall_valid cleared until a real edge so
       the next 1 ms poll cannot re-lock on the stale state. */
    g_board.hall_valid = 0u;
    AppFault_Report(FAULT_HALL_LOST);
    S5_UnlockToOl();
    return;
  }
  if (g_dbg_hall_lost_ms != 0u)
  {
    if (g_hall_lost_flt_cnt < 0xFFFFu)
    {
      g_hall_lost_flt_cnt++;
    }
    g_dbg_hall_lost_ms = 0u;
  }
}

static void S5_ServiceIfRun(void)
{
  int16_t speed_abs;

  if (s_if_run_ms < (uint16_t)BOARD_S5_OL_MIN_MS)
  {
    s_lock_stable_ms = 0u;
    return;
  }
  if ((g_board.hall_valid == 0u) || (s_hall_invalid != 0u))
  {
    s_lock_stable_ms = 0u;
    return;
  }
  /* Only hand off when the rotor actually turns the commanded way. */
  if ((g_spd.speed_fb_rpm * ((dir_inv != 0u) ? -1 : 1)) < 0)
  {
    s_lock_stable_ms = 0u;
    return;
  }

  speed_abs = g_spd.speed_fb_rpm;
  if (speed_abs < 0)
  {
    speed_abs = (int16_t)(-speed_abs);
  }
  if (s_hfb_filtered > speed_abs)
  {
    speed_abs = s_hfb_filtered;
  }

  if (speed_abs >= (int16_t)BOARD_S5_OL_HANDOFF_RPM)
  {
    if (s_lock_stable_ms < 60000u)
    {
      s_lock_stable_ms++;
    }
    if (s_lock_stable_ms >= (uint16_t)BOARD_S5_OL_LOCK_MS)
    {
      S5_LockSnap();
    }
  }
  else if (s_lock_stable_ms > 0u)
  {
    s_lock_stable_ms--;
  }
}

static void S5_TryHandoff(void)
{
  switch (s_state)
  {
    case APP_STATE_HALL_LOCK:
      S5_ServiceLocked();
      break;
    case APP_STATE_IF_RUN:
      S5_ServiceIfRun();
      break;
    case APP_STATE_IDLE:
    default:
      if ((s_hall_invalid != 0u) || (g_board.hall_valid == 0u))
      {
        AppState_Set(APP_STATE_IF_RUN);
      }
      break;
  }
}

/* I-f helpers: startup-only, kept in Flash to save RAMCODE1 for the 16 kHz
   Hall closed-loop path. */
static void Ol_UpdateMotion(void)
{
  int16_t speed_abs;

  speed_abs = g_spd.speed_fb_rpm;
  if (speed_abs < 0)
  {
    speed_abs = (int16_t)(-speed_abs);
  }
  /* Both terms are non-negative here, so >>3 is exactly /8 (no libcall). */
  s_hfb_filtered = (int16_t)(((((int32_t)s_hfb_filtered * 7) +
                               (int32_t)speed_abs)) >> 3);

  if (s_ol_motion != 0u)
  {
    if (s_motion_ms < 60000u)
    {
      s_motion_ms++;
    }
    return;
  }

  if (s_hfb_filtered >= (int16_t)BOARD_S4_OL_MOTION_RPM)
  {
    if (s_motion_ms < 60000u)
    {
      s_motion_ms++;
    }
    if (s_motion_ms >= (uint16_t)BOARD_S4_OL_MOTION_HOLD_MS)
    {
      s_ol_motion = 1u;
    }
  }
  else
  {
    s_motion_ms = 0u;
  }
}

static int16_t Ol_RampCeiling(int16_t target_rpm)
{
  uint16_t accel_ms;
  int16_t ceiling;

  if (s_motion_ms < (uint16_t)BOARD_S4_OL_MOTION_HOLD_MS)
  {
    accel_ms = 0u;
  }
  else
  {
    accel_ms = (uint16_t)(s_motion_ms - (uint16_t)BOARD_S4_OL_MOTION_HOLD_MS);
  }

  if (accel_ms >= (uint16_t)BOARD_S4_OL_DTH_RAMP_MS)
  {
    return target_rpm;
  }

#if (BOARD_S4_OL_DTH_RAMP_MS == 1500u)
  /* /1500 == *2796>>22; AC5 does not fold constant division itself */
  ceiling = (int16_t)((int32_t)BOARD_S4_OL_PULL_RPM +
            (int16_t)((((uint32_t)((int32_t)target_rpm - (int32_t)BOARD_S4_OL_PULL_RPM) *
                       (uint32_t)accel_ms) * 2796u) >> 22));
#else
  ceiling = (int16_t)((int32_t)BOARD_S4_OL_PULL_RPM +
            ((((int32_t)target_rpm - (int32_t)BOARD_S4_OL_PULL_RPM) * (int32_t)accel_ms) /
             (int32_t)BOARD_S4_OL_DTH_RAMP_MS));
#endif
  return ceiling;
}

static int16_t Ol_CmdRpm(void)
{
  int16_t target_rpm;
  int16_t ceiling;

  if (s_if_run_ms < (uint16_t)BOARD_S4_OL_ALIGN_MS)
  {
    s_ol_cmd_rpm = 0;
    s_ol_slew_div = 0u;
    return 0;
  }

  Ol_UpdateMotion();

  if (s_ol_motion == 0u)
  {
    s_ol_cmd_rpm = (int16_t)BOARD_S4_OL_PULL_RPM;
    s_ol_slew_div = 0u;
    return s_ol_cmd_rpm;
  }

  target_rpm = (int16_t)BOARD_S5_OL_CMD_RPM;
  if (target_rpm < (int16_t)BOARD_S4_OL_PULL_RPM)
  {
    target_rpm = (int16_t)BOARD_S4_OL_PULL_RPM;
  }

  ceiling = Ol_RampCeiling(target_rpm);
  if (s_ol_cmd_rpm < ceiling)
  {
    if (++s_ol_slew_div >= (uint16_t)BOARD_S4_OL_SLEW_DIV)
    {
      s_ol_slew_div = 0u;
      s_ol_cmd_rpm++;
    }
  }

  if (s_ol_cmd_rpm < (int16_t)BOARD_S4_OL_PULL_RPM)
  {
    s_ol_cmd_rpm = (int16_t)BOARD_S4_OL_PULL_RPM;
  }
  if (s_ol_cmd_rpm > target_rpm)
  {
    s_ol_cmd_rpm = target_rpm;
  }
  return s_ol_cmd_rpm;
}

/* Convert mechanical rpm to per-PWM-tick electrical angle increment in
   Q16 * 256 (8 fractional bits). Runs in the 1 ms task only.
   d_theta(Q16) = rpm * Pp * 65536 / (60 * f_pwm). */
static int32_t Ol_RpmToStepQ8(int32_t rpm)
{
  uint64_t num;
  uint64_t den;
  int32_t step;

  if (rpm <= 0)
  {
    return 0;
  }
  num = (uint64_t)(uint32_t)rpm * (uint64_t)(uint32_t)BOARD_POLE_PAIRS *
        65536ull * 256ull;
  den = 60ull * (uint64_t)(uint32_t)BOARD_PWM_FREQ_KHZ * 1000ull;
  step = (int32_t)(num / den);
  /* I-f / calibration must rotate the same way as the closed loop. */
  if (dir_inv != 0u)
  {
    step = -step;
  }
  return step;
}

/* Clamp runtime calibration rpm magnitude to a safe range. */
static int32_t Cal_RpmValue(void)
{
  int32_t rpm = (int32_t)cal_rpm;

  if (rpm < 0)
  {
    rpm = -rpm;
  }
  if (rpm < 1)
  {
    rpm = 1;
  }
  if (rpm > 1000)
  {
    rpm = 1000;
  }
  return rpm;
}

/* PWM-tick accumulator: integer Q16 part plus 8 fractional bits carried. */
RAM_FN static int16_t Ol_AccumulateStep(int32_t *acc, int32_t step_q8)
{
  int16_t dth;

  *acc += step_q8;
  dth = (int16_t)(*acc >> 8);
  *acc -= ((int32_t)dth << 8);
  return dth;
}

/* 1 ms open-loop update: motion filter/confirm, rpm ramp and precomputed
   per-tick step. Keeps division and long math out of the 16 kHz path. */
static void App1ms_UpdateOl(void)
{
  if (s_state == APP_STATE_IF_RUN)
  {
    s_ol_cmd_rpm = Ol_CmdRpm();
    s_ol_step_q8 = Ol_RpmToStepQ8((int32_t)s_ol_cmd_rpm);
  }
  else if (s_state == APP_STATE_CAL)
  {
    s_cal_step_q8 = Ol_RpmToStepQ8(Cal_RpmValue());
  }
  else
  {
    s_ol_step_q8 = 0;
    s_ol_phase_acc = 0;
  }
}

static void Cal_Stop(uint8_t result)
{
  cal_result = result;
  stop_reason = 8u;
  S3_StopSafe();
  run_req = 0u;
}

/* Calibration 1 ms monitor: total run time, edge timeout, ISR stop request.
   Any failure latches once and never auto-retries. */
static void App1ms_CalUpdate(void)
{
  uint32_t timeout_ticks;

  if (s_state != APP_STATE_CAL)
  {
    return;
  }
  if (s_cal_ms < 65535u)
  {
    s_cal_ms++;
  }
  cal_ms = s_cal_ms;

  if (s_cal_stop_req != 0u)
  {
    Cal_Stop(s_cal_stop_code);
    return;
  }
#if (MOTOR_CAL_TIME_MS != 0)
  if (s_cal_ms >= (uint16_t)MOTOR_CAL_TIME_MS)
  {
    Cal_Stop(CAL_RES_TIMEOUT);
    return;
  }
#endif
  timeout_ticks = (uint32_t)MOTOR_CAL_EDGE_TIMEOUT_MS *
                  (uint32_t)BOARD_PWM_FREQ_KHZ;
  if ((g_board.jeoseq_count - s_cal_last_edge_tick) > timeout_ticks)
  {
    Cal_Stop(CAL_RES_EDGE_TIMEOUT);
  }
}

/* Calibration Iq reference: Id=0, Iq ramps from 0 to signed target. */
static void App1ms_CalCurrent(void)
{
  int32_t target;
  int32_t iq;

  target = (int32_t)BOARD_CAL_IQ_CNT;
  if (dir_inv != 0u)
  {
    target = -target;
  }
  if (s_cal_ms >= (uint16_t)MOTOR_CAL_RAMP_MS)
  {
    iq = target;
  }
  else
  {
    iq = (target * (int32_t)s_cal_ms) / (int32_t)MOTOR_CAL_RAMP_MS;
  }
  g_il.id_ref = 0;
  g_il.iq_ref = (int16_t)iq;
  cal_iq_ref = (int16_t)iq;
}

static int16_t IqCmd_Limit(int16_t iq)
{
  int16_t ref_sign = (dir_inv != 0u) ? -1 : 1;
  int16_t speed_abs;

  speed_abs = g_spd.speed_fb_rpm;
  if (speed_abs < 0)
  {
    speed_abs = (int16_t)(-speed_abs);
  }
  /* No regen braking below the Hall speed floor while driving: torque
     opposite to the commanded direction kills edge flow and leaves the
     speed PI in a locked-rotor stalemate. spd_ref=0 is a stop request,
     so braking is allowed all the way down there. */
  if ((speed_abs < (int16_t)BOARD_SPD_BRAKE_MIN_RPM) && (spd_ref > 0) &&
      ((iq * ref_sign) < 0))
  {
    iq = 0;
  }
  /* The drive-direction low-speed floor and the vector ceiling live in
     App1ms_LimitCurrentRefs(), applied to both Id and Iq at once. */
  if ((iq * ref_sign) > (int16_t)BOARD_SPD_IQ_MAX)
  {
    iq = (int16_t)(ref_sign * (int16_t)BOARD_SPD_IQ_MAX);
  }
  if ((iq * ref_sign) < (int16_t)(-BOARD_SPD_IQ_BRAKE))
  {
    iq = (int16_t)(-ref_sign * (int16_t)BOARD_SPD_IQ_BRAKE);
  }
  return iq;
}

static int16_t IqCmd(void)
{
  int16_t iq;

  if (s_state == APP_STATE_IF_RUN)
  {
    if (s_if_run_ms < (uint16_t)BOARD_S4_OL_ALIGN_MS)
    {
      return 0;
    }
#if (BOARD_IF_USE_ID != 0)
    /* A-mode: the pull is pure Id, Iq stays 0. */
    return 0;
#else
    /* Legacy Iq pull: same sign as the commanded direction. */
    return (dir_inv != 0u) ? (int16_t)(-BOARD_S4_OL_PULL_IQ)
                           : (int16_t)BOARD_S4_OL_PULL_IQ;
#endif
  }

  if (spd_en == 0u)
  {
    /* Manual current mode also follows dir_inv: positive iq_ref always
       produces torque along the selected direction. */
    return (dir_inv != 0u) ? (int16_t)(-iq_ref) : iq_ref;
  }

  if ((s_state == APP_STATE_HALL_LOCK) && (s_lock_hold_ms > 0u))
  {
#if (BOARD_IF_USE_ID != 0)
    /* Precomputed in the 1 ms task: no division on the PWM path. */
    if ((spd_en != 0u) &&
        (s_handoff_ms <= (uint16_t)BOARD_HANDOFF_RAMP_MS))
    {
      return s_handoff_iq;
    }
#endif
    return s_lock_hold_iq;
  }

  iq = g_spd.iq_cmd_cnt;
  return IqCmd_Limit(iq);
}

static int16_t IdCmd_AlignCurrent(void)
{
  uint16_t elapsed_ms = s_if_run_ms;
  int32_t id_current;

  if (elapsed_ms > (uint16_t)BOARD_S4_OL_ALIGN_MS)
  {
    elapsed_ms = (uint16_t)BOARD_S4_OL_ALIGN_MS;
  }
#if (BOARD_S4_OL_ALIGN_MS == 600u)
  /* /600 == *3495>>21; AC5 does not fold constant division itself */
  id_current = (((int32_t)BOARD_S4_OL_ALIGN_ID * (int32_t)elapsed_ms) * 3495) >> 21;
#elif (BOARD_S4_OL_ALIGN_MS == 200u)
  /* /200 == *5243>>20 */
  id_current = (((int32_t)BOARD_S4_OL_ALIGN_ID * (int32_t)elapsed_ms) * 5243) >> 20;
#else
  id_current = ((int32_t)BOARD_S4_OL_ALIGN_ID * (int32_t)elapsed_ms) /
               (int32_t)BOARD_S4_OL_ALIGN_MS;
#endif
  return (int16_t)id_current;
}

static int16_t IdCmd(void)
{
#if (BOARD_FW_ID_MAX != 0)
  int16_t speed_abs;
  int32_t over_speed;
#endif

  if ((s_state == APP_STATE_IF_RUN) &&
      (s_if_run_ms < (uint16_t)BOARD_S4_OL_ALIGN_MS))
  {
    return IdCmd_AlignCurrent();
  }

#if (BOARD_IF_USE_ID != 0)
  if (s_state == APP_STATE_IF_RUN)
  {
    /* A-mode: keep the align current as the rotating pull field. */
    return (int16_t)BOARD_S4_OL_PULL_IQ;
  }
  if ((s_state == APP_STATE_HALL_LOCK) && (s_lock_hold_ms > 0u) &&
      (spd_en != 0u) &&
      (s_handoff_ms <= (uint16_t)BOARD_HANDOFF_RAMP_MS))
  {
    /* Precomputed in the 1 ms task: no division on the PWM path. */
    return s_handoff_id;
  }
#endif

#if (BOARD_FW_ID_MAX != 0)
  if ((s_state == APP_STATE_HALL_LOCK) && (spd_ref > (int16_t)BOARD_FW_START_RPM))
  {
    speed_abs = g_spd.speed_fb_rpm;
    if (speed_abs < 0)
    {
      speed_abs = (int16_t)(-speed_abs);
    }
    if (speed_abs > (int16_t)BOARD_FW_START_RPM)
    {
      over_speed = (int32_t)speed_abs - (int32_t)BOARD_FW_START_RPM;
#if (BOARD_FW_RPM_SPAN == 1500)
      return (int16_t)(-((over_speed * (int32_t)BOARD_FW_ID_MAX * 2796) >> 22));
#else
      return (int16_t)(-(over_speed * (int32_t)BOARD_FW_ID_MAX) /
                       (int32_t)BOARD_FW_RPM_SPAN);
#endif
    }
  }
#endif
  /* BOARD_FW_ID_MAX == 0: field weakening disabled, no division per tick. */
  return 0;
}

/* Current-reference limits (official uIsetMin/uIsetMax idea).
   Runs in the 1 ms task: one division per ms is negligible, and keeping it
   out of the 16 kHz path preserves the ISR budget.
   mag = |I| approximated by alpha-max-beta-min: max + 3/8*min (error < 4%).

   MIN: drive-direction current floor (low speed + startup). Only in the Hall
        closed loop with the speed loop active; I-f already pulls more.
   MAX: global vector ceiling, scales Id and Iq together to keep the angle. */
static void App1ms_LimitCurrentRefs(void)
{
  int32_t id = g_il.id_ref;
  int32_t iq = g_il.iq_ref;
  int32_t max_cnt = (int32_t)BOARD_ISET_MAX_CNT;
  int32_t min_cnt = (int32_t)BOARD_ISET_MIN_CNT;
  int16_t ref_sign;
  int16_t speed_abs;
  int32_t ad;
  int32_t aq;
  int32_t mag;

  /* Drive-direction floor at low speed / startup: never let the torque
     command collapse while the rotor is still below the Hall edge floor.
     Requires a non-zero speed target: spd_ref=0 means "stop", so no floor.
     At speed the PI must be free to command zero (no-load overspeed). */
  speed_abs = g_spd.speed_fb_rpm;
  if (speed_abs < 0)
  {
    speed_abs = (int16_t)(-speed_abs);
  }
  ref_sign = (dir_inv != 0u) ? -1 : 1;
  if ((min_cnt > 0) && (spd_ref > 0) &&
      (s_state == APP_STATE_HALL_LOCK) && (spd_en != 0u) &&
      (speed_abs < (int16_t)LOW_SPEED_IQ_KICK) &&
      ((iq * ref_sign) >= 0) && ((iq * ref_sign) < min_cnt))
  {
    iq = (int32_t)(ref_sign * min_cnt);
    g_il.iq_ref = (int16_t)iq;
  }

  ad = (id < 0) ? -id : id;
  aq = (iq < 0) ? -iq : iq;
  if (ad > aq)
  {
    mag = ad + (((aq * 3) >> 3));
  }
  else
  {
    mag = aq + (((ad * 3) >> 3));
  }

  /* Vector clamp: scale both axes so sqrt(id^2+iq^2) stays under the limit. */
  if ((max_cnt > 0) && (mag > max_cnt))
  {
    g_il.id_ref = (int16_t)((id * max_cnt) / mag);
    g_il.iq_ref = (int16_t)((iq * max_cnt) / mag);
  }
}

/* Current references change at 1 ms (align ramp / handoff / speed loop).
   The 16 kHz ISR only runs the current PI, saving its cycle budget. */
static void App1ms_UpdateCurrentRefs(void)
{
  int16_t iq;
  uint16_t t;
  uint16_t total;

#if (BOARD_DECOUPLE_EN != 0)
  BoardIl_UpdateDecoupling(g_board.udc_raw);
  g_il.decouple_en = ((run_req != 0u) &&
                      (s_state == APP_STATE_HALL_LOCK) &&
                      (g_board.hall_valid != 0u) &&
                      (g_board.moe_on != 0u) &&
                      (g_board.ocp_latched == 0u) && (soft_oc == 0u)) ? 1u : 0u;
#endif

  if ((run_req == 0u) || (g_board.moe_on == 0u) ||
      (g_board.ocp_latched != 0u) || (soft_oc != 0u))
  {
    g_il.id_ref = 0;
    g_il.iq_ref = 0;
    return;
  }

  /* Soft stop: scale the Id/Iq vector down to zero over BOARD_STOP_RAMP_MS
     so the phase currents decay as a shrinking sine. Disabling MOE with the
     current still flowing cuts the sine off instantly (no tail). */
  if (s_stop_ramp_active != 0u)
  {
    t = s_stop_ramp_ms;
    total = (uint16_t)BOARD_STOP_RAMP_MS;
    if (t < total)
    {
      s_stop_ramp_ms = (uint16_t)(t + 1u);
      g_il.id_ref = (int16_t)(((int32_t)s_stop_id0 * (int32_t)(total - t)) /
                              (int32_t)total);
      g_il.iq_ref = (int16_t)(((int32_t)s_stop_iq0 * (int32_t)(total - t)) /
                              (int32_t)total);
      return;
    }
    g_il.id_ref = 0;
    g_il.iq_ref = 0;
    s_stop_ramp_active = 0u;
    return;
  }

  if (s_state == APP_STATE_CAL)
  {
    App1ms_CalCurrent();
    App1ms_LimitCurrentRefs();
    return;
  }

  g_il.id_ref = IdCmd();
  iq = IqCmd();
  g_il.iq_ref = iq;
  App1ms_LimitCurrentRefs();

}

static void AppStage_Start(void)
{
#if (BOARD_S1_SOFT_OC_ENABLE != 0)
  s_oc_hit = 0u;
#endif
  stop_reason = 0u;
  stop_ioc = 0;
  stop_iph = 0u;
  s_udc_ov_ms = 0u;
  s_udc_lv_ms = 0u;
  udc_fault = 0u;
#if (MOTOR_UDC_AUTO_RESTART != 0)
  s_udc_was_run = 0u;
#endif
  s_udc_rec_ms = 0u;
  fault_code = (uint8_t)FAULT_NONE;
  s_lock_stable_ms = 0u;
  g_dbg_hall_lost_ms = 0u;
  s_drop_ms = 0u;
  s_stall_cnt = 0u;
  s_stall_ok_ms = 0u;
  s_step_last = 0xFFu;
  s_hall_state_last = 0xFFu;
  s_interp_sign = (dir_inv != 0u) ? -1 : 1;
  s_advance_acc_q16 = 0;
  s_edge_period_ticks = 320u;
  s_prev_period_ticks = 0u;
  s_hall_edge_tick = g_board.jeoseq_count;
  s_ol_slew_div = 0u;
  s_ol_motion = 0u;
  s_motion_ms = 0u;
  s_hfb_filtered = 0;
  s_ol_cmd_rpm = 0;
  s_lock_hold_ms = 0u;
  s_lock_hold_iq = 0;
  s_cl_offset_q16 = 0;
  s_cl_offset_need = 0u;
  s_phase_adv_q16 = 0;
  s_hall_invalid = 0u;
  s_if_run_ms = 0u;
  s_fault_ms = 0u;
  s_fault_retry = 0u;
  s_fault_ok_ms = 0u;
  s_stop_ramp_active = 0u;
  s_stop_ramp_ms = 0u;
#if (BOARD_IF_USE_ID != 0)
  s_handoff_ms = 0u;
#endif
  g_board.isr_cyc_max = 0u;
  g_board.isr_ovf = 0u;
  g_board.isr_ovf_cnt = 0u;
  BoardIl_Reset();
  BoardSpd_Reset();
  BoardHall_Poll();
  BoardComp_ClearFault();
  /* Hardware OCP is armed from the first PWM tick; software OC is active
     immediately too. */
  BoardPwm_BreakEnable();
  s_ol_step_q8 = 0;
  s_ol_phase_acc = 0;
  s_cal_latched = (angle_mode != 0u) ? 1u : 0u;
  if (s_cal_latched != 0u)
  {
    /* Calibration: simulated angle Iq drag, Hall observed only. */
    AppState_Set(APP_STATE_CAL);
    s_cal_ms = 0u;
    cal_ms = 0u;
    cal_result = CAL_RES_RUNNING;
    cal_sim_angle_q16 = 0u;
    cal_hall_angle_q16 = 0u;
    cal_angle_diff_q16 = 0;
    cal_edge_diff_q16 = 0;
    cal_zero_coarse_q16 = 0;
    cal_hall_dir = 0;
    cal_hall_edges = 0u;
    cal_iq_ref = 0;
    cal_dir_mismatch = 0u;
    s_cal_phase_acc = 0;
    s_cal_step_q8 = Ol_RpmToStepQ8(Cal_RpmValue());
    s_cal_last_edge_tick = g_board.jeoseq_count;
    s_cal_step_last = 0xFFu;
    s_cal_mismatch_cnt = 0u;
    s_cal_edge_flag = 0u;
    s_cal_stop_req = 0u;
    s_cal_stop_code = 0u;
    s_hall_raw_q16 = 0u;
    s_angle_q16 = 0u;
  }
  else
  {
    AppState_Set(APP_STATE_IF_RUN);
    s_angle_q16 = (uint16_t)(S3_StepToDAxis(S3_HallToStep(g_board.hall_state)) +
                             (uint16_t)hall_compensation);
  }
  BoardPwm_SetTestMidDuty();
  BoardPwm_EnableAll();
  BoardPwm_MoeEnable(ENABLE);
}

#if (BOARD_ISR_STATS_ENABLE != 0)
static void App1ms_UpdateClocks(void)
{
  uint16_t t_now = BoardIsrTim_Cnt();

  g_board.tim14_dms = BoardIsrTim_Delta(s_cal_t0, t_now);
  s_cal_t0 = t_now;
  g_board.jeo_dms = (uint16_t)(g_board.jeoseq_count - s_cal_j0);
  s_cal_j0 = g_board.jeoseq_count;
}
#endif

static void App1ms_UpdateHall(void)
{
  BoardHall_Poll();
  if ((g_board.hall_state == 0u) || (g_board.hall_state == 7u))
  {
    s_hall_invalid = 1u;
    g_board.hall_valid = 0u;
  }
  else
  {
    s_hall_invalid = 0u;
  }
}

static void App1ms_UpdateAdvance(void)
{
  if (s_advance_dirty != 0u)
  {
    uint32_t period_ticks = s_edge_period_ticks;
    uint16_t advance_q16;
    /* 4-tick floor: 48 ticks would clamp 3000 rpm (~27 ticks) to a
       half-sector advance and leave an angle jump at each edge. */
    if (period_ticks < 4u)
    {
      period_ticks = 4u;
    }
    /* DEG60_Q16 / period, replaced by Q20 reciprocal (no runtime divide) */
    advance_q16 = (uint16_t)(((uint32_t)DEG60_Q16 *
                              BoardQ_RecipQ20((uint16_t)period_ticks)) >> 20);
#if (BOARD_HALL_SECTOR_COMP_EN != 0)
    /* Low speed: scale by the learned width. The step cannot change inside
       this 1 ms window because a new edge immediately sets the table slope. */
    advance_q16 = (uint16_t)(((uint32_t)advance_q16 *
                              hall_step_scale_q8[s_step]) >> 8);
#endif
    s_advance_q16 = advance_q16;
    s_advance_dirty = 0u;
  }
}

static void App1ms_UpdatePhaseAdvance(void)
{
  int16_t adv_deg10;
  int32_t adv_max_q16;
  int32_t target_q16;
  int16_t current_q16;
  int16_t speed_rpm;

  if (s_state != APP_STATE_HALL_LOCK)
  {
    s_phase_adv_q16 = 0;
    return;
  }

  adv_deg10 = hall_adv_deg10;
  if (adv_deg10 < 0)
  {
    adv_deg10 = 0;
  }
  else if (adv_deg10 > (int16_t)BOARD_HALL_ADV_DEG10_MAX)
  {
    adv_deg10 = (int16_t)BOARD_HALL_ADV_DEG10_MAX;
  }
  adv_max_q16 = ((int32_t)adv_deg10 * 65536L) / 3600L;

  /* Advance follows the signed speed: + forward, - reverse. */
  speed_rpm = g_spd.speed_fb_rpm;
  target_q16 = ((int32_t)speed_rpm * adv_max_q16) /
               (int32_t)BOARD_HALL_ADV_REF_RPM;
  if (target_q16 > adv_max_q16)
  {
    target_q16 = adv_max_q16;
  }
  else if (target_q16 < -adv_max_q16)
  {
    target_q16 = -adv_max_q16;
  }

  current_q16 = s_phase_adv_q16;
  current_q16 = (int16_t)(current_q16 +
                ((target_q16 - current_q16) >> BOARD_HALL_ADV_LPF_SHIFT));
  s_phase_adv_q16 = current_q16;
}

#if (BOARD_IF_USE_ID != 0)
/* Precompute the Id->Iq handoff vector in the 1 ms task so the 16 kHz path
   only reads two int16 values. Amplitude fades PULL_IQ -> hold while the
   vector rotates 0 -> 90 deg, keeping |I| from collapsing mid-handoff. */
static void App1ms_UpdateHandoff(void)
{
  uint16_t t;
  int16_t hold_abs;
  int32_t amp;
  int32_t alpha_q16;
  int32_t sin_cos;
  int16_t sin_q15;
  int16_t cos_q15;

  if ((s_state != APP_STATE_HALL_LOCK) || (s_lock_hold_ms == 0u) ||
      (spd_en == 0u))
  {
    return;
  }
  t = s_handoff_ms;
  if (t > (uint16_t)BOARD_HANDOFF_RAMP_MS)
  {
    t = (uint16_t)BOARD_HANDOFF_RAMP_MS;
  }
  hold_abs = s_handoff_iq_max;
  if (hold_abs < 0)
  {
    hold_abs = (int16_t)(-hold_abs);
  }
  amp = (int32_t)BOARD_S4_OL_PULL_IQ +
        (((int32_t)hold_abs - (int32_t)BOARD_S4_OL_PULL_IQ) * (int32_t)t) /
        (int32_t)BOARD_HANDOFF_RAMP_MS;
  alpha_q16 = ((int32_t)t * 16384L) / (int32_t)BOARD_HANDOFF_RAMP_MS;
  sin_cos = BoardSvm_CalSinCos((int16_t)alpha_q16);
  sin_q15 = (int16_t)(sin_cos >> 16);
  cos_q15 = (int16_t)(sin_cos & 0xFFFF);
  s_handoff_id = (int16_t)((amp * (int32_t)cos_q15) >> 15);
  s_handoff_iq = (int16_t)((amp * (int32_t)sin_q15) >> 15);
  if (dir_inv != 0u)
  {
    s_handoff_iq = (int16_t)(-s_handoff_iq);
  }
}
#endif

static void App1ms_RunSpeedLoop(void)
{
  if ((s_state == APP_STATE_HALL_LOCK) && (spd_en != 0u))
  {
    g_spd.speed_ref_rpm = (dir_inv != 0u) ? (int16_t)(-spd_ref) : spd_ref;
    if (s_lock_hold_ms > 0u)
    {
      s_lock_hold_ms--;
      BoardSpd_Seed(g_spd.speed_fb_rpm, s_lock_hold_iq);
    }
    else
    {
      BoardSpd_Run(1u);
    }
  }
  else
  {
    /* Manual current mode must still end the lock-hold window. */
    if ((s_state == APP_STATE_HALL_LOCK) && (s_lock_hold_ms > 0u))
    {
      s_lock_hold_ms--;
    }
    BoardSpd_Run(0u);
  }
}

static void App1ms_ServiceFault(void)
{
  int16_t speed_abs;

  /* A stop request wins: never re-enable the bridge behind the user's back. */
  if ((run_req == 0u) || (s_state == APP_STATE_IDLE))
  {
    s_fault_ms = 0u;
    return;
  }

  if (s_state == APP_STATE_CAL)
  {
    /* Calibration: latch the first fault and stop; never auto-retry. */
    if ((g_board.moe_on == 0u) || (g_board.ocp_latched != 0u) ||
        (soft_oc != 0u))
    {
      if (g_board.ocp_latched != 0u)
      {
        AppFault_Report(FAULT_OCP_HW);
      }
      Cal_Stop(CAL_RES_FAULT);
    }
    s_fault_ms = 0u;
    return;
  }

  if ((g_board.moe_on != 0u) && (g_board.ocp_latched == 0u) &&
      (soft_oc == 0u))
  {
    s_fault_ms = 0u;
    s_fault_retry = 0u;
    s_fault_ok_ms = (uint16_t)FAULT_OK_RESET_MS;
    return;
  }
  s_fault_ok_ms = 0u;
  if (g_board.ocp_latched != 0u)
  {
    AppFault_Report(FAULT_OCP_HW);
  }
  if (g_board.isr_ovf != 0u)
  {
    AppFault_Report(FAULT_ISR_OVF);
  }
#if (MOTOR_OCP_RECOVER_EN == 0)
  if (g_board.ocp_latched != 0u)
  {
    stop_reason = 6u;
    run_req = 0u;
    s_fault_ms = 0u;
    return;
  }
#endif

  if (++s_fault_ms <= FAULT_RECOVER_MS)
  {
    return;
  }
  s_fault_ms = FAULT_RECOVER_MS;

  soft_oc = 0u;
  BoardComp_ClearFault();
  if (g_board.ocp_latched != 0u)
  {
    /* Comparator still high: keep MOE off and retry next millisecond. */
    return;
  }

  BoardPwm_BreakEnable();
  if (s_fault_retry < 255u)
  {
    s_fault_retry++;
  }
  if (s_fault_retry > FAULT_RETRY_MAX)
  {
    /* Too many re-enable attempts: stop and wait for a user restart. */
    run_req = 0u;
    stop_reason = 2u;
    AppFault_Report(FAULT_RETRY_LIMIT);
    s_fault_ms = 0u;
    return;
  }
  /* Neutral duty before re-enabling: the CCRs may still hold the duty that
     was active when the fault tripped. */
  BoardPwm_SetTestMidDuty();
  BoardIl_Reset();
#if (BOARD_S1_SOFT_OC_ENABLE != 0)
  s_oc_hit = 0u;
#endif
  BoardPwm_MoeEnable(ENABLE);
  if (g_board.moe_on == 0u)
  {
    return;
  }
  s_fault_ms = 0u;

  if (s_state == APP_STATE_HALL_LOCK)
  {
    speed_abs = g_spd.speed_fb_rpm;
    if (speed_abs < 0)
    {
      speed_abs = (int16_t)(-speed_abs);
    }
    /* Keep Hall FOC if the rotor is still spinning; I-f restart is worse. */
    if (speed_abs >= RE_LOCK_MIN_RPM)
    {
      s_lock_hold_iq = (dir_inv != 0u) ? (int16_t)(-RE_LOCK_HOLD_IQ)
                                       : (int16_t)RE_LOCK_HOLD_IQ;
      s_lock_hold_ms = RE_LOCK_HOLD_MS;
#if (BOARD_IF_USE_ID != 0)
      s_handoff_ms = 0u;
      s_handoff_id = (int16_t)BOARD_S4_OL_PULL_IQ;
      s_handoff_iq = 0;
      s_handoff_iq_max = s_lock_hold_iq;
#endif
      BoardSpd_Seed((dir_inv != 0u) ? (int16_t)(-speed_abs) : speed_abs,
                    s_lock_hold_iq);
      g_spd.speed_ref_rpm = (dir_inv != 0u) ? (int16_t)(-spd_ref) : spd_ref;
    }
    else
    {
      S5_UnlockToOl();
    }
  }
  else
  {
    /* OCP during I-f: restart from align instead of freezing the shaft. */
    s_if_run_ms = 0u;
    s_ol_motion = 0u;
    s_motion_ms = 0u;
    s_ol_cmd_rpm = 0;
    s_ol_slew_div = 0u;
    s_hfb_filtered = 0;
    s_lock_stable_ms = 0u;
    s_drop_ms = 0u;
    BoardIl_Reset();
    BoardSpd_Reset();
  }
}

static void App1ms_ServiceState(void)
{
  if ((run_req != 0u) && (g_board.moe_on != 0u) &&
      (g_board.ocp_latched == 0u) && (soft_oc == 0u))
  {
    /* Only a sustained healthy run clears the retry counter; a 1 ms blip
       between faults must not defeat the retry limit. */
    if (s_fault_ok_ms < (uint16_t)FAULT_OK_RESET_MS)
    {
      s_fault_ok_ms++;
    }
    else
    {
      s_fault_retry = 0u;
    }
    if (s_state == APP_STATE_CAL)
    {
      /* Calibration never uses speed PI or automatic Hall handoff. */
      BoardSpd_Run(0u);
    }
    else
    {
      App1ms_RunSpeedLoop();
      S5_TryHandoff();
    }
  }
  else
  {
    BoardSpd_Run(0u);
    App1ms_ServiceFault();
  }
}

void AppStage_Init(void)
{
  BoardPwm_EnableAll();
  BoardPwm_SetTestMidDuty();
  BoardSvm_Init();
  BoardIl_Init();
  BoardSpd_Init();
  BoardAdc_CaptureOffset();
  BoardHall_Poll();

#if (MOTOR_CAL_MODE_EN != 0)
  /* Calibration never starts automatically: wait for run_req=1. */
  run_req = 0u;
#endif
}

static void App1ms_RampClOffset(void)
{
  /* Ease the inherited OL->Hall angle offset to zero so the voltage vector
     parks on the Hall q-axis deterministically. Large offsets snap in ISR. */
  if ((s_state == APP_STATE_HALL_LOCK) && (s_cl_offset_need == 0u) &&
      (s_cl_offset_q16 != 0))
  {
    if (s_cl_offset_q16 > 0)
    {
      s_cl_offset_q16 = (s_cl_offset_q16 > CL_OFFSET_RAMP_Q16) ?
                        (int16_t)(s_cl_offset_q16 - CL_OFFSET_RAMP_Q16) : 0;
    }
    else
    {
      s_cl_offset_q16 = (s_cl_offset_q16 < -CL_OFFSET_RAMP_Q16) ?
                        (int16_t)(s_cl_offset_q16 + CL_OFFSET_RAMP_Q16) : 0;
    }
  }
}

/* Software OC backup: hardware COMP->TIM1 Break is the fast path; this 1 ms
   check catches sustained overcurrent without spending ISR cycles. */
#if (BOARD_S1_SOFT_OC_ENABLE != 0)
static void App1ms_ServiceSoftOc(void)
{
  int16_t iu_abs;
  int16_t iv_abs;
  int16_t iw_abs;

  if ((g_board.offset_ready == 0u) || (g_board.moe_on == 0u))
  {
    return;
  }

  iu_abs = g_board.iu;
  iv_abs = g_board.iv;
  iw_abs = g_board.iw;
  if (iu_abs < 0)
  {
    iu_abs = (int16_t)(-iu_abs);
  }
  if (iv_abs < 0)
  {
    iv_abs = (int16_t)(-iv_abs);
  }
  if (iw_abs < 0)
  {
    iw_abs = (int16_t)(-iw_abs);
  }
  if ((iu_abs > (int16_t)BOARD_S1_SOFT_OC_CNT) ||
      (iv_abs > (int16_t)BOARD_S1_SOFT_OC_CNT) ||
      (iw_abs > (int16_t)BOARD_S1_SOFT_OC_CNT))
  {
    if ((iu_abs >= iv_abs) && (iu_abs >= iw_abs))
    {
      stop_ioc = iu_abs;
      stop_iph = 0u;
    }
    else if (iv_abs >= iw_abs)
    {
      stop_ioc = iv_abs;
      stop_iph = 1u;
    }
    else
    {
      stop_ioc = iw_abs;
      stop_iph = 2u;
    }
    if (++s_oc_hit >= 2u)
    {
      soft_oc = 1u;
      stop_reason = 1u;
      AppFault_Report(FAULT_OCP_SW);
      s_oc_hit = 0u;
      S3_StopSafe();
      run_req = 0u;
    }
  }
  else if (s_oc_hit > 0u)
  {
    s_oc_hit--;
  }
}
#endif

/* Udc over/under-voltage protection + recovery. Runs in the 1 ms task.
   Trip: 5 ms beyond OVP/LVP. Recover: 200 ms inside OVP_REC/LVP_REC. */
static void App1ms_ServiceUdc(void)
{
  uint16_t raw;
  uint8_t recovered;

  if (g_board.offset_ready == 0u)
  {
    return;
  }
  raw = g_board.udc_raw;

  if (udc_fault != 0u)
  {
    /* An active Udc fault must not be bypassed by setting run_req=1. */
    if (run_req != 0u)
    {
      S3_StopSafe();
      run_req = 0u;
    }
    if (udc_fault == 1u)
    {
      recovered = (raw <= (uint16_t)BOARD_UDC_OVP_REC_CNT) ? 1u : 0u;
    }
    else
    {
      recovered = (raw >= (uint16_t)BOARD_UDC_LVP_REC_CNT) ? 1u : 0u;
    }

    if (recovered != 0u)
    {
      if (s_udc_rec_ms < 65535u)
      {
        s_udc_rec_ms++;
      }
      if (s_udc_rec_ms >= (uint16_t)MOTOR_UDC_RECOVER_MS)
      {
        udc_fault = 0u;
        s_udc_rec_ms = 0u;
        s_udc_ov_ms = 0u;
        s_udc_lv_ms = 0u;
        fault_code = (uint8_t)FAULT_NONE;
        stop_reason = 0u;
#if (MOTOR_UDC_AUTO_RESTART != 0)
        s_udc_was_run = 0u;
        /* Do not auto-restart when the speed command is zero: that would
           start the motor only for the zero-speed stop to cut it again. */
        if ((s_udc_was_run != 0u) && (run_req == 0u) && (spd_ref > 0) &&
            (angle_mode == 0u))
        {
          run_req = 1u;
        }
#endif
      }
    }
    else
    {
      s_udc_rec_ms = 0u;
    }
    return;
  }

  if (raw >= (uint16_t)BOARD_UDC_OVP_CNT)
  {
    if (s_udc_ov_ms < 255u)
    {
      s_udc_ov_ms++;
    }
    if (s_udc_ov_ms >= (uint8_t)MOTOR_UDC_FAULT_MS)
    {
      s_udc_ov_ms = (uint8_t)MOTOR_UDC_FAULT_MS;
#if (MOTOR_UDC_AUTO_RESTART != 0)
      s_udc_was_run = (run_req != 0u) ? 1u : 0u;
#endif
      udc_fault = 1u;
      AppFault_Report(FAULT_OVP);
      stop_reason = 3u;
      if (run_req != 0u)
      {
        if (s_state == APP_STATE_CAL)
        {
          cal_result = CAL_RES_FAULT;
        }
        S3_StopSafe();
        run_req = 0u;
      }
      return;
    }
  }
  else
  {
    s_udc_ov_ms = 0u;
  }

  if (run_req == 0u)
  {
    s_udc_lv_ms = 0u;
    return;
  }
  if (raw <= (uint16_t)BOARD_UDC_LVP_CNT)
  {
    if (s_udc_lv_ms < 255u)
    {
      s_udc_lv_ms++;
    }
    if (s_udc_lv_ms >= (uint8_t)MOTOR_UDC_FAULT_MS)
    {
      s_udc_lv_ms = (uint8_t)MOTOR_UDC_FAULT_MS;
#if (MOTOR_UDC_AUTO_RESTART != 0)
      s_udc_was_run = 1u;
#endif
      udc_fault = 2u;
      AppFault_Report(FAULT_LVP);
      stop_reason = 4u;
      if (s_state == APP_STATE_CAL)
      {
        cal_result = CAL_RES_FAULT;
      }
      S3_StopSafe();
      run_req = 0u;
    }
  }
  else
  {
    s_udc_lv_ms = 0u;
  }
}

/* Stall monitor: works in both I-f and Hall closed loop. The first event
   retries via I-f/align; MOTOR_STALL_TIMES events stop the drive. */
static void App1ms_ServiceStall(void)
{
  int16_t speed_abs;

  if ((run_req == 0u) || (g_board.moe_on == 0u) ||
      (soft_oc != 0u) || (udc_fault != 0u))
  {
    s_drop_ms = 0u;
    return;
  }
  if (s_state == APP_STATE_CAL)
  {
    /* Calibration has its own fixed time/edge limits. */
    s_drop_ms = 0u;
    return;
  }
  if (spd_ref <= (int16_t)MOTOR_STALL_RPM)
  {
    s_drop_ms = 0u;
    s_stall_ok_ms = 0u;
    return;
  }
  /* I-f start needs time to build torque against friction: exempt the whole
     align+pull ramp window (default 2000 ms) from stall re-align. */
  if ((s_state == APP_STATE_IF_RUN) &&
      (s_if_run_ms < (uint16_t)BOARD_IF_STALL_EXEMPT_MS))
  {
    s_drop_ms = 0u;
    return;
  }
  if ((s_state == APP_STATE_HALL_LOCK) && (s_lock_hold_ms != 0u))
  {
    s_drop_ms = 0u;
    return;
  }
  if (s_state == APP_STATE_IDLE)
  {
    s_drop_ms = 0u;
    return;
  }

  speed_abs = g_spd.speed_fb_rpm;
  if (speed_abs < 0)
  {
    speed_abs = (int16_t)(-speed_abs);
  }

  if (speed_abs < (int16_t)MOTOR_STALL_RPM)
  {
    s_stall_ok_ms = 0u;
    if (++s_drop_ms >= (uint16_t)MOTOR_STALL_MS)
    {
      s_drop_ms = 0u;
      if (MOTOR_STALL_TIMES != 0)
      {
        if (s_stall_cnt < 255u)
        {
          s_stall_cnt++;
        }
        if (s_stall_cnt >= (uint8_t)MOTOR_STALL_TIMES)
        {
          AppFault_Report(FAULT_STALL);
          stop_reason = 5u;
          S3_StopSafe();
          run_req = 0u;
          return;
        }
      }
      /* Retry from I-f/align, even if currently in I-f at 0 rpm. */
      S5_UnlockToOl();
    }
  }
  else
  {
    s_drop_ms = 0u;
    if (s_stall_ok_ms < (uint16_t)MOTOR_STALL_CLEAR_MS)
    {
      s_stall_ok_ms++;
    }
    if (s_stall_ok_ms >= (uint16_t)MOTOR_STALL_CLEAR_MS)
    {
      s_stall_cnt = 0u;
      s_stall_ok_ms = 0u;
    }
  }
}

/* Zero-speed stop: spd_ref=0 is a "stop" command, not "hold at 0 rpm".
   The speed loop first brakes the rotor naturally. Once it is below
   DETECT_RPM the current vector is ramped to zero over STOP_RAMP_MS, so the
   phase currents fade as a shrinking sine instead of being cut off by MOE.
   The bridge is dropped as soon as the ramp reaches zero. To run again:
   set spd_ref>0 and run_req=1. */
static void App1ms_ServiceZeroSpd(void)
{
  int16_t speed_abs;

  if (BOARD_STOP_RAMP_MS == 0)
  {
    return;
  }
  if ((run_req == 0u) || (s_state == APP_STATE_IDLE) ||
      (g_board.moe_on == 0u))
  {
    s_stop_ramp_active = 0u;
    return;
  }
  if (s_state == APP_STATE_CAL)
  {
    s_stop_ramp_active = 0u;
    return;
  }
  if (spd_ref > 0)
  {
    s_stop_ramp_active = 0u;
    return;
  }
  /* I-f has no reliable speed feedback. If a stop is requested during the
     pull phase, cut it right after align instead of letting it spin up and
     hand off to Hall, which would look like a self-restart. */
  if (s_state == APP_STATE_IF_RUN)
  {
    if (s_if_run_ms >= (uint16_t)BOARD_S4_OL_ALIGN_MS)
    {
      s_stop_ramp_active = 0u;
      stop_reason = 7u;
      S3_StopSafe();
      run_req = 0u;
    }
    return;
  }

  /* Wait until the rotor has actually slowed down. Latching the current and
     ramping it down while the motor is still spinning fast would cut the
     braking torque and lengthen the stop. */
  if (s_stop_ramp_active == 0u)
  {
    speed_abs = g_spd.speed_fb_rpm;
    if (speed_abs < 0)
    {
      speed_abs = (int16_t)(-speed_abs);
    }
    if (speed_abs > (int16_t)BOARD_STOP_DETECT_RPM)
    {
      return;
    }
    s_stop_id0 = g_il.id_ref;
    s_stop_iq0 = g_il.iq_ref;
    s_stop_ramp_ms = 0u;
    s_stop_ramp_active = 1u;
    return;
  }

  /* Current tail: the ISR keeps regulating a shrinking Id/Iq reference, so
     the phase currents decay as a sine of decreasing amplitude. */
  if (s_stop_ramp_ms < (uint16_t)BOARD_STOP_RAMP_MS)
  {
    return;
  }

  /* Current is already zero: dropping MOE now produces no step. */
  s_stop_ramp_active = 0u;
  stop_reason = 7u;
  S3_StopSafe();
  run_req = 0u;
}

void AppStage_On1ms(void)
{
  App1ms_ServiceUdc();
#if (BOARD_S1_SOFT_OC_ENABLE != 0)
  App1ms_ServiceSoftOc();
#endif
#if (BOARD_ISR_STATS_ENABLE != 0)
  App1ms_UpdateClocks();
#endif
  App1ms_UpdateHall();

  BoardSpd_On1ms();
  App1ms_UpdateAdvance();
  App1ms_UpdatePhaseAdvance();
  App1ms_RampClOffset();

  if (s_state == APP_STATE_IF_RUN)
  {
    if (s_if_run_ms < 60000u)
    {
      s_if_run_ms++;
    }
  }

  App1ms_UpdateOl();
  App1ms_CalUpdate();

#if (BOARD_IF_USE_ID != 0)
  if ((s_state == APP_STATE_HALL_LOCK) &&
      (s_handoff_ms < (uint16_t)BOARD_HANDOFF_RAMP_MS))
  {
    s_handoff_ms++;
  }
  App1ms_UpdateHandoff();
#endif

  App1ms_ServiceStall();
  App1ms_ServiceZeroSpd();
  App1ms_ServiceState();
  App1ms_UpdateCurrentRefs();
}

RAM_FN static void AppPwm_UpdateHallSample(void)
{
  BoardHall_Poll();
  if (g_board.hall_valid == 0u)
  {
    s_hall_state_last = 0xFFu;
    return;
  }
  if ((s_hall_invalid == 0u) &&
      (g_board.hall_state != s_hall_state_last))
  {
    BoardSpd_OnHallEdge(g_board.hall_state, g_board.jeoseq_count);
    s_step = S3_HallToStep(g_board.hall_state);
    s_hall_state_last = g_board.hall_state;
    if (s_state == APP_STATE_CAL)
    {
      uint8_t prev = s_cal_step_last;
      if (prev != 0xFFu)
      {
        uint8_t delta = (uint8_t)(s_step + 6u - prev);
        if (delta >= 6u)
        {
          delta = (uint8_t)(delta - 6u);
        }
        if ((delta == 1u) || (delta == 5u))
        {
          int8_t det = (delta == 1u) ? 1 : -1;
          int8_t expected = (dir_inv != 0u) ? -1 : 1;

          cal_hall_dir = det;
          if (cal_hall_edges < 65535u)
          {
            cal_hall_edges++;
          }
          s_cal_last_edge_tick = g_board.jeoseq_count;
          s_cal_edge_flag = 1u;
          if (det != expected)
          {
            if (s_cal_mismatch_cnt < 255u)
            {
              s_cal_mismatch_cnt++;
            }
            cal_dir_mismatch = s_cal_mismatch_cnt;
            if (s_cal_mismatch_cnt >= (uint8_t)MOTOR_CAL_DIR_MISMATCH_EDGES)
            {
              s_cal_stop_req = 1u;
              s_cal_stop_code = CAL_RES_DIR_MISMATCH;
            }
          }
          else
          {
            s_cal_mismatch_cnt = 0u;
            cal_dir_mismatch = 0u;
          }
        }
      }
      s_cal_step_last = s_step;
    }
  }
}

RAM_HOT static void AppPwm_UpdateElectricalAngle(void)
{
  if (s_state == APP_STATE_CAL)
  {
    /* Simulated angle drives the current loop; Hall angle is observed only. */
    int16_t dth = Ol_AccumulateStep(&s_cal_phase_acc, s_cal_step_q8);

    s_angle_q16 = (uint16_t)(s_angle_q16 + (uint16_t)dth);
    cal_sim_angle_q16 = s_angle_q16;
    if ((g_board.hall_valid != 0u) && (s_hall_invalid == 0u))
    {
      s_hall_raw_q16 = HallAngInterpRaw(s_step);
      s_hall_angle_q16 = s_hall_raw_q16;
      cal_hall_angle_q16 = s_hall_raw_q16;
      cal_angle_diff_q16 = (int16_t)(s_angle_q16 - s_hall_raw_q16);
      if (s_cal_edge_flag != 0u)
      {
        s_cal_edge_flag = 0u;
        cal_edge_diff_q16 = cal_angle_diff_q16;
        /* Iq drag: rotor d-axis is ~90 deg from the simulated angle at light
           load. The sign follows the actual Iq command sign, not dir_inv
           alone: Iq>0 -> +90 deg, Iq<0 -> -90 deg. */
        cal_zero_coarse_q16 = (int16_t)(cal_angle_diff_q16 +
            ((((BOARD_CAL_IQ_CNT < 0) ? 1u : 0u) ^
              ((dir_inv != 0u) ? 1u : 0u)) != 0u ? -DEG90_Q16 : DEG90_Q16));
      }
    }
    else
    {
      cal_hall_angle_q16 = 0u;
      cal_angle_diff_q16 = 0;
    }
    return;
  }
  if (s_state == APP_STATE_IF_RUN)
  {
    int16_t dth = Ol_AccumulateStep(&s_ol_phase_acc, s_ol_step_q8);

    s_angle_q16 = (uint16_t)(s_angle_q16 + (uint16_t)dth);
    s_hall_angle_q16 = s_angle_q16;
  }
  else if (g_board.hall_valid != 0u)
  {
    s_hall_raw_q16 = HallAngInterpRaw(s_step);
    s_hall_angle_q16 = (uint16_t)(s_hall_raw_q16 + (uint16_t)hall_compensation +
                                  (uint16_t)s_phase_adv_q16);
    if (s_cl_offset_need != 0u)
    {
      s_cl_offset_q16 = (int16_t)(s_angle_q16 - s_hall_angle_q16);
      /* A wildly-off OL pull angle (> ~66 deg) gives near-zero torque and
         rocking-stall cycles; snap to the Hall axis immediately. */
      if ((s_cl_offset_q16 > ANGLE_SNAP_Q16) ||
          (s_cl_offset_q16 < -ANGLE_SNAP_Q16))
      {
        s_cl_offset_q16 = 0;
      }
      s_cl_offset_need = 0u;
    }
    s_angle_q16 = (uint16_t)(s_hall_angle_q16 + (uint16_t)s_cl_offset_q16);
  }
  else
  {
    int16_t dth;

    AppState_Set(APP_STATE_IF_RUN);
    dth = Ol_AccumulateStep(&s_ol_phase_acc, s_ol_step_q8);
    s_angle_q16 = (uint16_t)(s_angle_q16 + (uint16_t)dth);
    s_hall_angle_q16 = s_angle_q16;
  }
}

RAM_HOT void AppStage_OnPwmTick(void)
{
  if ((run_req == 0u) || (g_board.moe_on == 0u) ||
      (g_board.ocp_latched != 0u) || (soft_oc != 0u))
  {
    return;
  }

  AppPwm_UpdateHallSample();
  AppPwm_UpdateElectricalAngle();
  dbg_angle_q16 = s_angle_q16;
  dbg_hall_raw_q16 = s_hall_raw_q16;
  dbg_hall_angle_q16 = s_hall_angle_q16;
  BoardIl_Step(g_board.iu, g_board.iv, s_angle_q16);
}

void AppStage_Loop(void)
{
  if (g_board.ms_flag != 0u)
  {
    g_board.ms_flag = 0u;
    AppStage_On1ms();
  }

  if ((soft_oc != 0u) && (run_req == 0u))
  {
    soft_oc = 0u;
#if (BOARD_S1_SOFT_OC_ENABLE != 0)
    s_oc_hit = 0u;
#endif
  }

  if (run_req != s_run_last)
  {
    s_run_last = run_req;
    if (run_req != 0u)
    {
      BoardComp_ClearFault();
    }
    if ((run_req != 0u) && (g_board.ocp_latched == 0u) &&
        (soft_oc == 0u) && (udc_fault == 0u))
    {
      AppStage_Start();
    }
    else
    {
      S3_StopSafe();
    }
  }

}
