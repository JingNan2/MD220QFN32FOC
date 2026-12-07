/**
  ******************************************************************************
  * @file    app_stage.c
  * @brief   Hall sensored FOC: I-f start -> Hall Park + current/speed loop.
  *          Watch: run_req, spd_ref, eang_ofs, kick_en
  *          No SMO / sensorless observer in this project.
  ******************************************************************************
  */
#include "app_stage.h"
#include "board_ctx.h"
#include "board_pwm.h"
#include "board_adc.h"
#include "board_comp.h"
#include "board_hall.h"
#include "board_uart.h"
#include "board_svm.h"
#include "board_il.h"
#include "board_spd.h"
#include "board_cfg.h"
#include "board_isrtim.h"
#include "ys32md220.h"

/* Watch */
volatile uint8_t  run_req = 1u;
volatile uint8_t  spd_en = 1u;
volatile int16_t  spd_ref = (int16_t)BOARD_SPD_REF_DEFAULT;
volatile int16_t  iq_ref = (int16_t)BOARD_IQ_REF_DEFAULT;
volatile uint8_t  dir_inv = 0u;
volatile uint8_t  hall_lead = 2u;
volatile int16_t  eang_ofs = 4000;
volatile uint8_t  dq_rot = 0u;
volatile uint8_t  kick_en = 0u;
volatile uint8_t  soft_oc = 0u;
volatile uint8_t  foc_lock = 0u; /* 1=Hall closed-loop FOC */

static uint8_t s_run_last = 0u;
static uint8_t s_oc_hit = 0u;
static uint8_t s_step = 0u;
static uint16_t s_ang = 0u;
static uint16_t s_hall_ang = 0u;
static uint8_t s_kick = 0u;
static uint8_t s_ol = 0u;
static uint16_t s_run_ms = 0u;
static uint16_t s_lock_ms = 0u;
static uint16_t s_ol_ms = 0u;
static uint16_t s_ol_run_ms = 0u;
static uint8_t s_hall_last = 0u;
static uint8_t s_hall_edges = 0u;
static uint16_t s_hall_base = 0u;
static uint32_t s_hall_edge_tick = 0u;
static uint32_t s_edge_period = 320u;
static uint16_t s_adv_step = 0u; /* angle advance per PWM tick (set per edge) */
static uint16_t s_adv_acc = 0u;  /* accumulated advance since last edge */
static uint8_t  s_adv_dirty = 0u; /* edge stored: recompute adv_step in 1ms */
static uint16_t s_cal_t0 = 0u;   /* TIM14 calibration snapshot */
static uint32_t s_cal_j0 = 0u;   /* jeoseq calibration snapshot */
static uint8_t s_step_last = 0xFFu;
static uint8_t s_kick_step = 0u;
static uint16_t s_kick_div = 0u;
static uint8_t s_pwm_div = 0u;
static uint16_t s_foc_warm = 0u;
static uint8_t s_senseless = 0u;
static uint8_t s_ol_motion = 0u;
static uint16_t s_motion_ms = 0u;
static int16_t s_hfb_f = 0;
static int16_t s_ol_cmd_rpm = 0;
static uint16_t s_ol_slew_div = 0u;
static uint8_t s_ocp_blank = 0u;
static uint16_t s_ocp_blank_ms = 0u;
static uint16_t s_lock_hold_ms = 0u;
static int16_t s_lock_hold_iq = 0;
static int16_t s_cl_ofs = 0;
static uint8_t s_cl_ofs_need = 0u;

static const uint8_t s_map[7] = {
  0u, 0u, 4u, 5u, 2u, 1u, 3u
};

static const uint8_t s_vec[6][3] = {
  {1, 2, 0},
  {1, 0, 2},
  {0, 1, 2},
  {2, 1, 0},
  {2, 0, 1},
  {0, 2, 1},
};

#define DEG60_Q16   (10923u)
#define DEG90_Q16   (16384u)

RAM_FN static uint8_t S3_HallToStep(uint8_t st)
{
  uint8_t lead = hall_lead;
  uint8_t step;
  if ((st < 1u) || (st > 6u))
  {
    return 0u;
  }
  if (lead > 5u)
  {
    lead = 5u;
  }
  step = (uint8_t)(s_map[st] + lead);   /* 0..10: cond-sub, no div on M0 */
  if (step >= 6u)
  {
    step = (uint8_t)(step - 6u);
  }
  if (dir_inv != 0u)
  {
    step = (uint8_t)(6u - step);        /* 1..6 */
    if (step >= 6u)
    {
      step = (uint8_t)(step - 6u);
    }
  }
  return step;
}

RAM_FN static uint16_t S3_StepToDAxis(uint8_t step)
{
  uint16_t q_ang;
  if (step >= 6u)                          /* caller guarantees 0..5; no div */
  {
    step = (uint8_t)(step - 6u);
  }
  q_ang = (uint16_t)((uint16_t)step * DEG60_Q16);
  q_ang = (uint16_t)(q_ang + (uint16_t)BOARD_S3_SVM_Q_OFS);
  if (dq_rot != 0u)
  {
    return (uint16_t)(q_ang + DEG90_Q16);
  }
  return (uint16_t)(q_ang - DEG90_Q16);
}

static uint16_t S3_KickDuty(void)
{
  uint32_t d = ((uint32_t)BOARD_PWM_PERIOD * (uint32_t)BOARD_S3_KICK_DUTY) / 100u;
  if (d < 1u)
  {
    d = 1u;
  }
  return (uint16_t)d;
}

static void S3_ApplyKick(uint8_t step)
{
  uint8_t i = step;
  if (i >= 6u)                 /* 0..11 in; cond-sub, no div on M0 */
  {
    i = (uint8_t)(i - 6u);
  }
  BoardPwm_ApplySixStep(s_vec[i][0], s_vec[i][1], s_vec[i][2], S3_KickDuty());
}

static void S3_KickEnd(uint8_t enter_ol)
{
  if (s_kick != 0u)
  {
    s_kick = 0u;
    BoardIl_Reset();
    BoardSpd_Reset();
    BoardPwm_EnableAll();
    s_foc_warm = 0u;
    s_ol = enter_ol;
    if (enter_ol != 0u)
    {
      s_ang = (uint16_t)(S3_StepToDAxis(s_step) + (uint16_t)eang_ofs);
    }
  }
}

static void S3_StopSafe(void)
{
  BoardPwm_MoeEnable(DISABLE);
  s_kick = 0u;
  s_ol = 0u;
  s_ocp_blank = 0u;
  s_ocp_blank_ms = 0u;
  s_run_ms = 0u;
  s_lock_ms = 0u;
  foc_lock = 0u;
  BoardIl_Reset();
  BoardSpd_Reset();
  BoardPwm_SetTestMidDuty();
  BoardPwm_EnableAll();
  BoardPwm_BreakEnable();
}

RAM_FN static uint16_t HallAngInterp(uint8_t step)
{
  uint16_t base;
  uint32_t now;

  now = g_board.jeoseq_count;
  base = (uint16_t)(S3_StepToDAxis(step) + (uint16_t)eang_ofs);
  if (step != s_step_last)
  {
    if (s_step_last != 0xFFu)
    {
      uint32_t p = now - s_hall_edge_tick;
      if ((p >= 48u) && (p < 8000u))
      {
        s_edge_period = p;
      }
    }
    /* division deferred to the 1ms task: uidiv is a Flash library call and
       this edge branch is part of the per-tick peak (hmax) at 16kHz */
    s_adv_dirty = 1u;
    s_adv_acc = 0u;
    s_step_last = step;
    s_hall_base = base;
    s_hall_edge_tick = now;
    return base;
  }

  s_adv_acc = (uint16_t)(s_adv_acc + s_adv_step);
  if (s_adv_acc > (uint16_t)(DEG60_Q16 - 64u))
  {
    s_adv_acc = (uint16_t)(DEG60_Q16 - 64u);
  }
  return (uint16_t)(s_hall_base + s_adv_acc);
}

static void S5_LockSnap(void)
{
  int16_t fb;
  int16_t iq0;

  foc_lock = 1u;
  s_ol = 0u;
  s_lock_ms = 0u;

  fb = g_spd.spd_fb;
  if (fb < 0)
  {
    fb = (int16_t)(-fb);
  }
  if ((fb < 50) || (fb > 4500))
  {
    fb = s_ol_cmd_rpm;
  }
  if ((fb < 50) || (fb > 4500))
  {
    fb = (int16_t)BOARD_S5_OL_HANDOFF_RPM;
  }

  iq0 = g_il.iq_ref;
  if (iq0 < 0)
  {
    iq0 = (int16_t)(-iq0);
  }
  {
    /* cap hold current by target: full PULL_IQ held for LOCK_HOLD_MS
       blasts a 200rpm target ~70% past ref -> hunt/stall cycle */
    int32_t cap = ((int32_t)BOARD_S4_OL_PULL_IQ * (int32_t)spd_ref) / 3000;
    if (cap < 80)
    {
      cap = 80;
    }
    if (iq0 > (int16_t)cap)
    {
      iq0 = (int16_t)cap;
    }
  }
  if (iq0 < 80)
  {
    iq0 = 80;
  }

  BoardSpd_Seed(fb, iq0);
  g_spd.spd_ref = spd_ref;
  s_lock_hold_iq = iq0;
  s_lock_hold_ms = (uint16_t)BOARD_S5_LOCK_HOLD_MS;
  s_cl_ofs_need = 1u;
  s_step_last = 0xFFu;
  g_board.isr_ovf = 0u;
}

static void S5_UnlockToOl(void)
{
  foc_lock = 0u;
  s_ol = 1u;
  s_ol_ms = 0u;
  s_ol_run_ms = 0u;
  s_ol_motion = 0u;
  s_motion_ms = 0u;
  s_lock_ms = 0u;
  s_foc_warm = 0u;
  BoardIl_Reset();
  BoardSpd_Reset();
  BoardPwm_EnableAll();
}

static void Ol_UpdateMotion(void)
{
  int16_t hfb;
  int16_t sense;

  hfb = g_spd.spd_fb;
  if (hfb < 0)
  {
    hfb = (int16_t)(-hfb);
  }
  s_hfb_f = (int16_t)((((int32_t)s_hfb_f * 7) + (int32_t)hfb) / 8);
  sense = s_hfb_f;

  if (s_ol_motion != 0u)
  {
    if (s_motion_ms < 60000u)
    {
      s_motion_ms++;
    }
    return;
  }

  if (sense >= (int16_t)BOARD_S4_OL_MOTION_RPM)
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

static int16_t Ol_CmdRpm(void)
{
  int16_t tgt;
  int16_t ceiling;
  uint16_t t_acc;

  if (s_ol_run_ms < (uint16_t)BOARD_S4_OL_ALIGN_MS)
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

  /* I-f forced cmd (above lock threshold so Hall fb can catch) */
  tgt = (int16_t)BOARD_S5_OL_CMD_RPM;
  if (tgt < (int16_t)BOARD_S4_OL_PULL_RPM)
  {
    tgt = (int16_t)BOARD_S4_OL_PULL_RPM;
  }

  if (s_motion_ms < (uint16_t)BOARD_S4_OL_MOTION_HOLD_MS)
  {
    t_acc = 0u;
  }
  else
  {
    t_acc = (uint16_t)(s_motion_ms - (uint16_t)BOARD_S4_OL_MOTION_HOLD_MS);
  }
  if (t_acc >= (uint16_t)BOARD_S4_OL_DTH_RAMP_MS)
  {
    ceiling = tgt;
  }
  else
  {
#if (BOARD_S4_OL_DTH_RAMP_MS == 1500u)
    /* /1500 == *2796>>22; AC5 won't fold const div */
    ceiling = (int16_t)((int32_t)BOARD_S4_OL_PULL_RPM +
              (int16_t)((((uint32_t)((int32_t)tgt - (int32_t)BOARD_S4_OL_PULL_RPM) *
                         (uint32_t)t_acc) * 2796u) >> 22));
#else
    ceiling = (int16_t)((int32_t)BOARD_S4_OL_PULL_RPM +
              ((((int32_t)tgt - (int32_t)BOARD_S4_OL_PULL_RPM) * (int32_t)t_acc) /
               (int32_t)BOARD_S4_OL_DTH_RAMP_MS));
#endif
  }

  /*
   * Force I-f omega up to handoff (do NOT clamp to hfb+LEAD).
   * Lead clamp caused deadlock: hfb~100, cmd<=140, never reach lock rpm.
   */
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
  if (s_ol_cmd_rpm > tgt)
  {
    s_ol_cmd_rpm = tgt;
  }
  return s_ol_cmd_rpm;
}

static uint16_t Ol_Dth(void)
{
  int32_t rpm;
  uint32_t dth;

  rpm = (int32_t)Ol_CmdRpm();
  if (rpm <= 0)
  {
    return 0u;
  }
#if (BOARD_POLE_PAIRS == 2u) && (BOARD_PWM_FREQ_KHZ == 8u)
  /* (rpm*2*65536)/240000 == (rpm*35792)>>16; AC5 won't fold const div */
  dth = ((uint32_t)rpm * 35792u) >> 16;
#elif (BOARD_POLE_PAIRS == 2u) && (BOARD_PWM_FREQ_KHZ == 16u)
  /* (rpm*2*65536)/480000 == (rpm*17896)>>16 */
  dth = ((uint32_t)rpm * 17896u) >> 16;
#else
  dth = ((uint32_t)rpm * (uint32_t)BOARD_POLE_PAIRS * 65536u) /
        (30u * (uint32_t)BOARD_PWM_FREQ_KHZ * 1000u);
#endif
  if (dth < 1u)
  {
    dth = 1u;
  }
  if (dth > 4000u)
  {
    dth = 4000u;
  }
  return (uint16_t)dth;
}

RAM_FN static int16_t IqCmd(void)
{
  int16_t iq;

  if (s_ol != 0u)
  {
    if (s_ol_run_ms < (uint16_t)BOARD_S4_OL_ALIGN_MS)
    {
      return 0;
    }
    /* keep full PULL_IQ regardless of target: the rotor must track the OL
       field; starving it at low refs caused slip -> random pull angle */
#if (BOARD_S4_OL_IQ_SIGN < 0)
    return (int16_t)(-BOARD_S4_OL_PULL_IQ);
#else
    return (int16_t)BOARD_S4_OL_PULL_IQ;
#endif
  }

  if (spd_en == 0u)
  {
    return iq_ref;
  }

  if ((foc_lock != 0u) && (s_lock_hold_ms > 0u))
  {
    return s_lock_hold_iq;
  }

  /* speed shaping lives in BoardSpd_Run — only safety cap + low-speed kick here */
  iq = g_spd.iq_cmd;
  /* no regen braking below the Hall speed floor: braking to zero kills
     edge flow -> spd_fb=0 -> PI winds up into a locked-rotor stalemate.
     Coast on friction instead, edges keep flowing, PI catches ref. */
  if ((iq < 0) && (g_spd.spd_fb >= 0) &&
      (g_spd.spd_fb < (int16_t)BOARD_SPD_BRAKE_MIN_RPM))
  {
    iq = 0;
  }
  if ((g_spd.spd_fb < 80) && (g_spd.spd_fb >= 0) &&
      (spd_ref > 0) && (iq >= 0) && (iq < (int16_t)BOARD_SPD_IQ_START))
  {
    iq = (int16_t)BOARD_SPD_IQ_START;
  }
  if (iq > (int16_t)BOARD_SPD_IQ_MAX)
  {
    iq = (int16_t)BOARD_SPD_IQ_MAX;
  }
  if (iq < (int16_t)(-BOARD_SPD_IQ_BRAKE))
  {
    iq = (int16_t)(-BOARD_SPD_IQ_BRAKE);
  }
  return iq;
}

RAM_FN static int16_t IdCmd(void)
{
  uint16_t t;
  int32_t id;
#if (BOARD_FW_ID_MAX != 0)
  int16_t hfb;
  int32_t over;
#endif

  if ((s_ol != 0u) && (s_ol_run_ms < (uint16_t)BOARD_S4_OL_ALIGN_MS))
  {
    t = s_ol_run_ms;
    if (t > (uint16_t)BOARD_S4_OL_ALIGN_MS)
    {
      t = (uint16_t)BOARD_S4_OL_ALIGN_MS;
    }
#if (BOARD_S4_OL_ALIGN_MS == 600u)
    /* /600 == *3495>>21 (max 220*600*3495 < 2^31); AC5 won't fold const div */
    id = (((int32_t)BOARD_S4_OL_ALIGN_ID * (int32_t)t) * 3495) >> 21;
#else
    id = ((int32_t)BOARD_S4_OL_ALIGN_ID * (int32_t)t) /
         (int32_t)BOARD_S4_OL_ALIGN_MS;
#endif
    return (int16_t)id;
  }

#if (BOARD_FW_ID_MAX != 0)
  if ((foc_lock != 0u) && (spd_ref > (int16_t)BOARD_FW_START_RPM))
  {
    hfb = g_spd.spd_fb;
    if (hfb < 0)
    {
      hfb = (int16_t)(-hfb);
    }
    if (hfb > (int16_t)BOARD_FW_START_RPM)
    {
      over = (int32_t)hfb - (int32_t)BOARD_FW_START_RPM;
#if (BOARD_FW_RPM_SPAN == 1500)
      /* /1500 == *2796>>22; AC5 won't fold const div (M0 no divider) */
      id = -((over * (int32_t)BOARD_FW_ID_MAX * 2796) >> 22);
#else
      id = -(over * (int32_t)BOARD_FW_ID_MAX) / (int32_t)BOARD_FW_RPM_SPAN;
#endif
      if (id < (int32_t)(-BOARD_FW_ID_MAX))
      {
        id = (int32_t)(-BOARD_FW_ID_MAX);
      }
      return (int16_t)id;
    }
  }
#endif
  /* BOARD_FW_ID_MAX == 0: FW disabled — the old code still ran the division
     (x*0/1500) every current-loop tick @>2200rpm, ~50cyc of pure waste */
  return 0;
}

static void S5_TryHandoff(void)
{
  int16_t hfb;
  int16_t fb;
  int16_t lo;

  if (s_kick != 0u)
  {
    return;
  }

  if (foc_lock != 0u)
  {
    hfb = g_spd.spd_fb;
    if (hfb < 0)
    {
      hfb = (int16_t)(-hfb);
    }
    if ((s_lock_hold_ms == 0u) &&
        (spd_ref > (int16_t)BOARD_S5_OL_CMD_RPM) &&  /* was >200: stalled-rotor
        restart is only safe when ref is above the OL pull speed */
        (hfb < (int16_t)BOARD_S5_OL_DROP_RPM))
    {
      if (++s_lock_ms > 400u)
      {
        S5_UnlockToOl();
      }
    }
    else
    {
      s_lock_ms = 0u;
    }
    return;
  }

  if (s_ol != 0u)
  {
    if (s_ol_run_ms < (uint16_t)BOARD_S5_OL_MIN_MS)
    {
      s_ol_ms = 0u;
      return;
    }
    if ((g_board.hall_valid == 0u) || (s_senseless != 0u))
    {
      s_ol_ms = 0u;
      return;
    }
    fb = g_spd.spd_fb;
    if (fb < 0)
    {
      fb = (int16_t)(-fb);
    }
    /* prefer LPF — raw hfb chatters and kept resetting the lock timer */
    if (s_hfb_f > fb)
    {
      fb = s_hfb_f;
    }
    lo = (int16_t)BOARD_S5_OL_HANDOFF_RPM;
    if (fb >= lo)
    {
      if (s_ol_ms < 60000u)
      {
        s_ol_ms++;
      }
      if (s_ol_ms >= (uint16_t)BOARD_S5_OL_LOCK_MS)
      {
        S5_LockSnap();
      }
    }
    else if (s_ol_ms > 0u)
    {
      s_ol_ms--; /* soft decay: one dip must not wipe progress */
    }
    return;
  }

  if ((s_senseless != 0u) || (g_board.hall_valid == 0u))
  {
    s_ol = 1u;
  }
}

void AppStage_Init(void)
{
  BoardPwm_EnableAll();
  BoardPwm_SetTestMidDuty();
  BoardSvm_Init();
  BoardIl_Init();
  BoardSpd_Init();
  BoardAdc_CaptureOffset(BOARD_ADC_OFFSET_SAMPLES);
  BoardHall_Poll();

  BoardUart_PutStr("HallFOC: I-f -> Hall Park + speed\r\n");
  BoardUart_PutStr("run_req=1 then set spd_ref\r\n");
}

void AppStage_On1ms(void)
{
  /* clock calibration: TIM14 delta + jeoseq delta per 1ms SysTick */
  {
    uint16_t t_now = BoardIsrTim_Cnt();
    g_board.tim14_dms = BoardIsrTim_Delta(s_cal_t0, t_now);
    s_cal_t0 = t_now;
    g_board.jeo_dms = (uint16_t)(g_board.jeoseq_count - s_cal_j0);
    s_cal_j0 = g_board.jeoseq_count;
  }

  BoardHall_Poll();
  if ((run_req != 0u) && (g_board.moe_on != 0u) && (s_run_ms < 60000u))
  {
    s_run_ms++;
  }

  if ((g_board.hall_state == 0u) || (g_board.hall_state == 7u))
  {
    s_senseless = 1u;
    g_board.hall_valid = 0u;
  }
  else
  {
    s_senseless = 0u;
  }

  if ((s_senseless == 0u) && (g_board.hall_valid != 0u) &&
      (g_board.hall_state != s_hall_last) &&
      (g_board.hall_state >= 1u) && (g_board.hall_state <= 6u))
  {
    if ((s_hall_last >= 1u) && (s_hall_last <= 6u))
    {
      s_hall_edges++;
    }
    s_hall_last = g_board.hall_state;
  }
  else if ((s_senseless == 0u) && (g_board.hall_valid != 0u) && (s_hall_last == 0u))
  {
    s_hall_last = g_board.hall_state;
  }

  BoardSpd_On1ms(g_board.systick_ms);

  /* deferred from HallAngInterp edge branch: division lives in the 1ms
     task (Flash), not in the PWM tick */
  if (s_adv_dirty != 0u)
  {
    uint32_t p = s_edge_period;
    if (p < 48u)
    {
      p = 48u;
    }
    s_adv_step = (uint16_t)((uint32_t)DEG60_Q16 / p);
    s_adv_dirty = 0u;
  }

  /* ease the (small) inherited OL->Hall angle offset to zero over ~200ms so
     the voltage vector parks on the Hall q-axis deterministically */
  if ((foc_lock != 0u) && (s_cl_ofs_need == 0u) && (s_cl_ofs != 0))
  {
    if (s_cl_ofs > 0)
    {
      s_cl_ofs = (s_cl_ofs > 164) ? (int16_t)(s_cl_ofs - 164) : 0;
    }
    else
    {
      s_cl_ofs = (s_cl_ofs < -164) ? (int16_t)(s_cl_ofs + 164) : 0;
    }
  }
  if (s_ol != 0u)
  {
    if (s_ol_run_ms < 60000u)
    {
      s_ol_run_ms++;
    }
  }

  if (s_ocp_blank != 0u)
  {
    if (++s_ocp_blank_ms >= (uint16_t)BOARD_S5_OCP_BLANK_MS)
    {
      s_ocp_blank = 0u;
      s_ocp_blank_ms = 0u;
      BoardComp_ClearFault();
      BoardPwm_BreakEnable();
    }
  }

  if (s_kick != 0u)
  {
    if (++s_kick_div >= (uint16_t)BOARD_S3_KICK_STEP_MS)
    {
      s_kick_div = 0u;
      if (s_hall_edges < (uint8_t)BOARD_S3_KICK_EDGES)
      {
        s_kick_step++;
        if (s_kick_step >= 6u)
        {
          s_kick_step = 0u;
        }
      }
    }
    if ((s_run_ms >= (uint16_t)BOARD_S3_KICK_MIN_MS) &&
        (s_hall_edges >= (uint8_t)BOARD_S3_KICK_EDGES))
    {
      S3_KickEnd(0u);
    }
    else if (s_run_ms >= (uint16_t)BOARD_S3_KICK_MAX_MS)
    {
      S3_KickEnd(1u);
    }
  }
  else if ((run_req != 0u) && (g_board.moe_on != 0u))
  {
    /* spd_en=0: current-loop only (iq_ref); still allow I-f -> Hall lock */
    if ((foc_lock != 0u) && (spd_en != 0u))
    {
      g_spd.spd_ref = spd_ref;
      if (s_lock_hold_ms > 0u)
      {
        s_lock_hold_ms--;
        BoardSpd_Seed(g_spd.spd_fb, s_lock_hold_iq);
      }
      else
      {
        BoardSpd_Run(1u);
      }
    }
    else
    {
      BoardSpd_Run(0u);
    }
    S5_TryHandoff();
  }
  else
  {
    BoardSpd_Run(0u);
    if (foc_lock != 0u)
    {
      if ((g_board.moe_on == 0u) || (g_board.ocp_latched != 0u) ||
          (soft_oc != 0u))
      {
        if (++s_lock_ms > 80u)
        {
          int16_t hb = g_spd.spd_fb;
          if (hb < 0)
          {
            hb = (int16_t)(-hb);
          }
          soft_oc = 0u;
          BoardComp_ClearFault();
          BoardPwm_BreakEnable();
          s_ocp_blank = 1u;
          s_ocp_blank_ms = 0u;
          BoardPwm_MoeEnable(ENABLE);
          s_lock_ms = 0u;
          /* CSV OCP@1.7k: keep Hall FOC if still spinning — I-f restart is worse */
          if (hb >= 400)
          {
            s_lock_hold_iq = 120;
            s_lock_hold_ms = 250u;
            BoardSpd_Seed(hb, s_lock_hold_iq);
            g_spd.spd_ref = spd_ref;
          }
          else
          {
            S5_UnlockToOl();
          }
        }
      }
      else
      {
        S5_TryHandoff();
      }
    }
  }
}

RAM_FN void AppStage_OnPwmTick(void)
{
  int16_t au;
  int16_t av;
  int16_t iq;
  uint16_t t_h0;
  uint16_t t_i0;
  uint16_t dcyc;

  if (soft_oc != 0u)
  {
    return;
  }

  if ((++s_pwm_div & 3u) == 0u)
  {
    if ((s_ocp_blank == 0u) && (s_lock_hold_ms == 0u) &&
        (s_kick == 0u) &&
        (g_board.offset_ready != 0u) && (g_board.moe_on != 0u))
    {
      au = g_board.iu;
      av = g_board.iv;
      if (au < 0) { au = (int16_t)(-au); }
      if (av < 0) { av = (int16_t)(-av); }
      if ((au > (int16_t)BOARD_S1_SOFT_OC_CNT) || (av > (int16_t)BOARD_S1_SOFT_OC_CNT))
      {
        if (++s_oc_hit >= 4u)
        {
          soft_oc = 1u;
          s_oc_hit = 0u;
          S3_StopSafe();
          run_req = 0u;
          return;
        }
      }
      else if (s_oc_hit > 0u)
      {
        s_oc_hit--;
      }
    }
  }

  if ((run_req == 0u) || (g_board.moe_on == 0u) || (g_board.ocp_latched != 0u))
  {
    return;
  }

  /* Hall edge timestamp every PWM tick: /4 polling added ±4tick jitter */
  t_h0 = BoardIsrTim_Cnt();
  BoardHall_Poll();
  if ((g_board.hall_valid != 0u) && (s_senseless == 0u))
  {
    BoardSpd_OnHallEdge(g_board.hall_state, g_board.jeoseq_count);
  }
  if (g_board.hall_valid != 0u)
  {
    s_step = S3_HallToStep(g_board.hall_state);
  }

  if (s_kick != 0u)
  {
    uint8_t ks = (s_hall_edges >= (uint8_t)BOARD_S3_KICK_EDGES) ? s_step : s_kick_step;
    s_ang = (uint16_t)(S3_StepToDAxis(ks) + (uint16_t)eang_ofs);
    s_hall_ang = s_ang;
    S3_ApplyKick(ks);
    s_step_last = 0xFFu;
    return;
  }

  if (s_foc_warm < (uint16_t)BOARD_S5_FOC_WARM_PWM)
  {
    s_foc_warm++;
  }

  /* angle + current loop every PWM tick. Was: loop every 2nd tick to dodge
     Flash-era ovf; with RAM exec cycm peak is 3095/6000, full rate is free */
  if (s_ol != 0u)
  {
    s_ang = (uint16_t)(s_ang + Ol_Dth());
    s_hall_ang = s_ang;
  }
  else if (g_board.hall_valid != 0u)
  {
    s_hall_ang = HallAngInterp(s_step);
    if (s_cl_ofs_need != 0u)
    {
      s_cl_ofs = (int16_t)(s_ang - s_hall_ang);
      /* inherited OL pull angle is random w.r.t. rotor at low-speed handoff;
         a wildly-off vector (>~66deg) produces near-zero/negative torque ->
         rocking-stall-restart cycles. Snap to the Hall axis immediately;
         small offsets ease out in On1ms instead. */
      if ((s_cl_ofs > 12000) || (s_cl_ofs < -12000))
      {
        s_cl_ofs = 0;
      }
      s_cl_ofs_need = 0u;
    }
    s_ang = (uint16_t)(s_hall_ang + (uint16_t)s_cl_ofs);
  }
  else
  {
    s_ol = 1u;
    s_ang = (uint16_t)(s_ang + Ol_Dth());
    s_hall_ang = s_ang;
  }

  dcyc = BoardIsrTim_Delta(t_h0, BoardIsrTim_Cnt());
  if (dcyc > g_board.isr_cyc_hall)
  {
    g_board.isr_cyc_hall = dcyc;
  }

  t_i0 = BoardIsrTim_Cnt();
  g_il.id_ref = IdCmd();
  iq = IqCmd();
  iq_ref = iq;
  g_il.iq_ref = iq;
  BoardIl_Step(g_board.iu, g_board.iv, s_ang);
  dcyc = BoardIsrTim_Delta(t_i0, BoardIsrTim_Cnt());
  if (dcyc > g_board.isr_cyc_il)
  {
    g_board.isr_cyc_il = dcyc;
  }
}

void AppStage_Loop(void)
{
  if ((soft_oc != 0u) && (run_req == 0u))
  {
    soft_oc = 0u;
    s_oc_hit = 0u;
  }

  if (run_req != s_run_last)
  {
    s_run_last = run_req;
    if (run_req != 0u)
    {
      BoardComp_ClearFault();
    }
    if ((run_req != 0u) && (g_board.ocp_latched == 0u) && (soft_oc == 0u))
    {
      s_oc_hit = 0u;
      s_run_ms = 0u;
      s_hall_edges = 0u;
      s_lock_ms = 0u;
      s_ol_ms = 0u;
      s_ol_run_ms = 0u;
      s_step_last = 0xFFu;
      s_edge_period = 320u;
      s_hall_edge_tick = g_board.jeoseq_count;
      s_ol = 0u;
      s_kick_div = 0u;
      s_pwm_div = 0u;
      s_foc_warm = 0u;
      s_ol_motion = 0u;
      s_motion_ms = 0u;
      s_hfb_f = 0;
      s_ol_cmd_rpm = 0;
      s_ol_slew_div = 0u;
      s_lock_hold_ms = 0u;
      s_lock_hold_iq = 0;
      s_cl_ofs = 0;
      s_cl_ofs_need = 0u;
      foc_lock = 0u;
      s_senseless = 0u;
      g_board.isr_cyc_max = 0u;
      g_board.isr_cyc_hall = 0u;
      g_board.isr_cyc_il = 0u;
      g_board.isr_ovf = 0u;
      g_board.isr_ovf_cnt = 0u;
      BoardIl_Reset();
      BoardSpd_Reset();
      BoardHall_Poll();
      s_hall_last = g_board.hall_state;
      s_kick_step = S3_HallToStep(s_hall_last);
      BoardPwm_BreakDisable();
      s_ocp_blank = 1u;
      s_ocp_blank_ms = 0u;
      BoardComp_ClearFault();
      s_kick = 0u;
      s_ol = 1u;
      s_foc_warm = 0u;
      s_ang = (uint16_t)(S3_StepToDAxis(s_kick_step) + (uint16_t)eang_ofs);
      BoardIl_Reset();
      BoardSpd_Reset();
      BoardPwm_SetTestMidDuty();
      BoardPwm_EnableAll();
      BoardPwm_MoeEnable(ENABLE);
    }
    else
    {
      S3_StopSafe();
    }
  }

  BoardUart_Poll();
}

uint8_t AppStage_GetStep(void)
{
  return s_step;
}

uint16_t AppStage_GetAngle(void)
{
  return s_ang;
}

uint8_t AppStage_GetDirInv(void)
{
  return dir_inv;
}

uint8_t AppStage_GetLead(void)
{
  return hall_lead;
}

int16_t AppStage_GetSpdFb(void)
{
  return g_spd.spd_fb;
}

int16_t AppStage_GetSpdRef(void)
{
  return spd_ref;
}

uint8_t AppStage_GetLock(void)
{
  return foc_lock;
}

uint8_t AppStage_GetSpdEn(void)
{
  return spd_en;
}

uint8_t AppStage_GetOl(void)
{
  return s_ol;
}
