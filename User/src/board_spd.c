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
#include "board_hall.h"
#include "board_il.h"

BoardSpd_t g_spd;

/* Diagnostic: duration of each Hall state 1..6 in PWM ticks (index 0 unused).
   hall_sector_ticks = latest sample, hall_sector_avg_ticks = 4-sample EMA. */
volatile uint16_t hall_sector_ticks[7];
volatile uint16_t hall_sector_avg_ticks[7];

volatile uint8_t  hall_sec_cap_en = 0u;
volatile uint8_t  hall_sec_cap_edges = 0u;
volatile uint16_t hall_sec_cap_cnt[6] = {0u};
volatile uint32_t hall_sec_cap_sum[6] = {0u};
static uint8_t s_sec_cap_skip_first = 0u;

void BoardSpd_SectorCapDisarm(void)
{
  hall_sec_cap_en = 0u;
}

/* Edge ISR helper (Flash execution, called at most once per Hall edge).
   The first interval after arming is a partial sector (already mid-sector when armed);
   discard it so sampling starts exactly on a Hall edge boundary and every step
   gets equal sample counts. */
static void SecCap_RecordEdge(uint8_t prev_state, uint16_t duration)
{
  uint8_t stp;
  if (s_sec_cap_skip_first != 0u)
  {
    s_sec_cap_skip_first = 0u;
    return;
  }
  stp = BoardHall_GetStep(prev_state);
  if (stp < 6u)
  {
    hall_sec_cap_sum[stp] += (uint32_t)duration;
    if (hall_sec_cap_cnt[stp] < 60000u) hall_sec_cap_cnt[stp]++;
    if (hall_sec_cap_edges < 255u) hall_sec_cap_edges++;
  }
}

void BoardSpd_SectorCapArm(void)
{
  uint8_t i;
  hall_sec_cap_en = 0u;
  hall_sec_cap_edges = 0u;
  for (i = 0u; i < 6u; i++)
  {
    hall_sec_cap_cnt[i] = 0u;
    hall_sec_cap_sum[i] = 0u;
  }
  s_sec_cap_skip_first = 1u;
  hall_sec_cap_en = 1u;
}

/* Per-step Hall geometry, indexed by step 0..5 (rotation order). Always
   present in the image so Web can read/write tables regardless of the macro.
   Runtime gated by hall_sector_comp_en; populated only by explicit offline
   measurement (Web steady-speed width capture or Flash V2 load), never by
   transient auto-learning. */
volatile uint16_t hall_step_ofs_q16[6] = {0u, 0u, 0u, 0u, 0u, 0u};
volatile uint16_t hall_step_scale_q8[6] = {256u, 256u, 256u, 256u, 256u, 256u};
volatile uint8_t  hall_step_geom_valid = 0u;
volatile uint8_t  hall_sector_comp_en = (uint8_t)MOTOR_HALL_SECTOR_COMP_EN;
static uint8_t s_geom_inited = 0u;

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
#define SPD_RPM_MAX              (BOARD_SPD_REF_MAX_RPM)  /* rpm, mechanical: follow ref ceiling so high speed is not rejected/clamped */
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

/* 边沿测速事件暂存队列（16 项，3000rpm 下可缓冲约 26ms）：
   ISR 单生产者写 s_pend_wr，后台单消费者写 s_pend_rd，读项完成后再推进读指针，免关中断 */
#define SPD_PEND_DEPTH   (16u)
#define SPD_PEND_MASK    (SPD_PEND_DEPTH - 1u)
static uint32_t s_pend_tick[SPD_PEND_DEPTH];
static uint8_t  s_pend_state[SPD_PEND_DEPTH];
static volatile uint8_t s_pend_wr = 0u;
static uint8_t s_pend_rd = 0u;

/* tick rate = PWM carrier (jeoseq once per PWM) */
#define SPD_TICK_HZ   ((uint32_t)BOARD_PWM_FREQ_KHZ * 1000u)
/* ~300 ms without an edge */
#define SPD_TIMEOUT_TICKS  ((uint32_t)BOARD_PWM_FREQ_KHZ * 300u)
/* rpm = SCALE * cnt * (65536/sum) >> 12; SCALE = 10*TICK_HZ/(16*Pp) */
#define SPD_RPM_SCALE \
  ((uint32_t)((10u * SPD_TICK_HZ) / (16u * BOARD_POLE_PAIRS)))

/* 初始化时生成邻接表；边沿处理中直接查表，不扫描学习映射。 */
static uint8_t s_next_positive[7];
static uint8_t s_next_negative[7];

static const int16_t s_default_step_ofs_q16[6] = MOTOR_HALL_STEP_OFS_Q16;

void BoardSpd_ClearHallGeometry(void)
{
  uint8_t step;
  int32_t b_cur, b_next, width_q16;

  for (step = 0u; step < 6u; step++)
  {
    hall_step_ofs_q16[step] = (uint16_t)s_default_step_ofs_q16[step];
  }
  /* 由 ofs 相邻扇区边界差自动推导 Q8 斜率 scale（与自学习测宽公式一致），
     换电机只需在 motor_param.h 维护 OFS 一张表，无需手工同步 SCALE 表。 */
  for (step = 0u; step < 6u; step++)
  {
    b_cur = (int32_t)step * 10923 + (int32_t)s_default_step_ofs_q16[step];
    if (step < 5u)
    {
      b_next = (int32_t)(step + 1u) * 10923 + (int32_t)s_default_step_ofs_q16[step + 1u];
    }
    else
    {
      b_next = 65536; /* 一圈电角度 65536 */
    }
    width_q16 = b_next - b_cur;
    if (width_q16 <= 0)
    {
      width_q16 = 10923; /* 偏移配置异常导致宽度非正时兜底按 60°，防负斜率 */
    }
    hall_step_scale_q8[step] = (uint16_t)(((uint32_t)width_q16 * 256u + 5461u) / 10923u);
  }
  hall_step_geom_valid = 1u;
  hall_sector_comp_en = (uint8_t)MOTOR_HALL_SECTOR_COMP_EN;
  s_geom_inited = 1u;
  for (step = 1u; step < 7u; step++)
  {
    hall_sector_ticks[step] = 0u;
    hall_sector_avg_ticks[step] = 0u;
  }
}

void BoardSpd_RebuildHallMap(void)
{
  uint8_t state;
  uint8_t step;
  uint8_t state_by_step[6] = {0u, 0u, 0u, 0u, 0u, 0u};

  for (state = 1u; state <= 6u; state++)
  {
    step = BoardHall_GetStep(state);
    if (step < 6u) state_by_step[step] = state;
  }
  for (step = 0u; step < 6u; step++)
  {
    state = state_by_step[step];
    s_next_positive[state] = state_by_step[(step == 5u) ? 0u : (step + 1u)];
    s_next_negative[state] = state_by_step[(step == 0u) ? 5u : (step - 1u)];
  }
  BoardSpd_Reset();
}

void BoardSpd_Init(void)
{
  /* Hall_Load (BoardHall_Init) already ran and initialized geometry:
     validated learned Flash V2 sector offsets take priority; macro defaults
     are the fallback from BoardSpd_ClearHallGeometry(). */
  if (s_geom_inited == 0u)
  {
    BoardSpd_ClearHallGeometry();
  }
  BoardPi_Init(&s_speed_pi,
               BOARD_PI_SPD_KP, BOARD_PI_SPD_KI, BOARD_PI_KC,
               BOARD_SPD_IQ_MAX, (int16_t)(-BOARD_SPD_IQ_BRAKE));
  BoardSpd_RebuildHallMap();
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
  /* 丢弃复位前尚未消化的历史边沿，避免旧 dt 进入新窗口 */
  s_pend_rd = s_pend_wr;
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
#elif (BOARD_PWM_FREQ_KHZ == 24u)
  /* /24 without a runtime divide: 21845/2^19 = 1/24 */
  g_spd.edge_period_ms = (uint16_t)((dt_ticks * 21845u) >> 19);
#else
  g_spd.edge_period_ms = (uint16_t)((dt_ticks * 1000u) / SPD_TICK_HZ);
#endif
}

/* 实际边沿测速与扇区统计计算（与原版逐行一致）：在后台循环或 1ms 任务中执行，
   dt_ticks 仍由边沿发生时刻捕获的 now_tick 计算，不受延后处理时间影响。 */
static void Spd_ProcessEdge(uint8_t hall_state, uint32_t now_tick)
{
  uint32_t dt_ticks;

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
  /* 合法性与方向一次判定：step 递增为正，逆序为负。 */
  if (s_next_positive[s_last_hall_state] == hall_state)
  {
    s_speed_sign = 1;
  }
  else if (s_next_negative[s_last_hall_state] == hall_state)
  {
    s_speed_sign = -1;
  }
  else
  {
    return;
  }

  dt_ticks = now_tick - s_last_edge_tick;
  if ((dt_ticks < 4u) || (dt_ticks > (SPD_TICK_HZ / 2u)))
  {
    s_last_hall_state = hall_state;
    s_last_edge_tick = now_tick;
    return;
  }

  /* The previous Hall state has just ended; record how long it lasted. */
  {
    uint8_t prev_state = s_last_hall_state;
    uint16_t duration = (uint16_t)dt_ticks;

    hall_sector_ticks[prev_state] = duration;
    if (hall_sec_cap_en != 0u)
    {
      SecCap_RecordEdge(prev_state, duration);
    }
    if (hall_sector_avg_ticks[prev_state] == 0u)
    {
      hall_sector_avg_ticks[prev_state] = duration;
    }
    else
    {
      hall_sector_avg_ticks[prev_state] =
          (uint16_t)((((uint32_t)hall_sector_avg_ticks[prev_state] * 3u) +
                      duration) >> 2);
    }
  }

  Spd_PushEdgePeriod(dt_ticks);
  s_last_hall_state = hall_state;
  s_last_edge_tick = now_tick;
  s_rpm_dirty = 1u;
  Spd_UpdateEdgePeriodMs(dt_ticks);
}

/* PWM ISR 内轻量入口：仅把边沿霍尔状态与精确时间戳写入无锁环形队列（约几十个周期），
   把原来约 400 周期的测速窗口、EMA 与周期换算移出重拍中断。 */
void BoardSpd_OnHallEdge(uint8_t hall_state, uint32_t now_tick)
{
  uint8_t wr = s_pend_wr;
  uint8_t next_wr = (uint8_t)((wr + 1u) & SPD_PEND_MASK);

  if (next_wr != s_pend_rd)
  {
    s_pend_tick[wr] = now_tick;
    s_pend_state[wr] = hall_state;
    s_pend_wr = next_wr;
  }
}

/* 后台单消费者消化边沿队列：先取数并推进读指针，再执行测速统计（处理期间新到边沿仅追加队尾） */
void BoardSpd_DrainEdges(void)
{
  while (s_pend_rd != s_pend_wr)
  {
    uint8_t rd = s_pend_rd;
    uint32_t tick = s_pend_tick[rd];
    uint8_t state = s_pend_state[rd];

    s_pend_rd = (uint8_t)((rd + 1u) & SPD_PEND_MASK);
    Spd_ProcessEdge(state, tick);
  }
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
  uint32_t now_tick;

  /* 兜底消化一次边沿队列，确保 1ms 超时与转速更新读取到本毫秒全部边沿 */
  BoardSpd_DrainEdges();
  now_tick = g_board.jeoseq_count;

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
  int16_t iq_seed;
  int16_t ref_abs;
  int32_t ff_cnt;
  int32_t integ_seed;

  /* 手动电流模式（spd_en=0）无扰切换预置：
     原逻辑把速度给定斜坡 s_ref_ramp_rpm 和积分器全部清零，一旦从手动模式切回速度环，
     给定从 0rpm 重新爬坡而电机仍在高速旋转，速度误差瞬间为大负值，PI 输出顶到 -BRAKE 下限
     强力刹车，导致掉速甚至触发 Hall Lost（fault_code=3）。
     现改为每 1ms 跟踪当前反馈转速与实际执行的 q 轴电流给定，使切回速度环第一拍从当前工况平滑起步。
     注：I-f 启动交接与停机重启均会经 BoardSpd_Seed / BoardSpd_Reset 重新覆写，不受此处预置影响。 */
  iq_seed = g_il.iq_ref;
  ref_abs = g_spd.speed_fb_rpm;
  if (ref_abs < 0)
  {
    ref_abs = (int16_t)(-ref_abs);
  }
  /* 扣除 Spd_AddFeedForward 会叠加的前馈分量，使切回第一拍总输出恰等于 iq_seed（无运行时除法） */
  ff_cnt = 0;
  if ((iq_seed != 0) && (ref_abs != 0))
  {
    ff_cnt = (((int32_t)BOARD_SPD_IQ_FF * (int32_t)ref_abs) * 2796) >> 23;
    if (g_spd.speed_fb_rpm < 0)
    {
      ff_cnt = -ff_cnt;
    }
  }
  integ_seed = (int32_t)iq_seed - ff_cnt;
  if (integ_seed > (int32_t)BOARD_SPD_IQ_MAX)
  {
    integ_seed = (int32_t)BOARD_SPD_IQ_MAX;
  }
  else if (integ_seed < (int32_t)(-BOARD_SPD_IQ_BRAKE))
  {
    integ_seed = (int32_t)(-BOARD_SPD_IQ_BRAKE);
  }

  BoardPi_Reset(&s_speed_pi);
  s_speed_pi.integrator_q15 = (integ_seed << 15);
  s_speed_pi.out = (int16_t)integ_seed;
  s_iq_slew_cnt = iq_seed;
  s_ref_ramp_rpm = g_spd.speed_fb_rpm;
  g_spd.iq_cmd_cnt = 0;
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
