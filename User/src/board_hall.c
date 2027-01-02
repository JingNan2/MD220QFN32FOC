/**
  ******************************************************************************
  * @file    board_hall.c
  * @brief   Hall GPIO + Gray-code validation (QFN32: HU=PF1 HV=PF0 HW=PB9).
  *          Valid one-bit edges pass immediately (no phase lag); 0/7 or
  *          non-adjacent states must persist for HALL_BAD_SAMPLES.
  *          Also owns: s_step_map, Flash V1/V2 sequence(+comp) dual-slot storage,
  *          and the sequence collector for hand-turn / powered self-learn.
  ******************************************************************************
  */
#include "board_hall.h"
#include "board_cfg.h"
#include "board_ctx.h"
#include "board_spd.h"
#include "ys32md220.h"

extern volatile int16_t hall_compensation;

/* PWM tick (g_board.jeoseq_count) of the last accepted Hall edge. */
volatile uint32_t hall_last_edge_tick = 0u;

/* 默认相序统一由 motor_param.h 的 MOTOR_HALL_DEFAULT_STEP_MAP 配置（约定 state 1 -> step 0）。 */
uint8_t s_step_map[7] = MOTOR_HALL_DEFAULT_STEP_MAP;
static const uint8_t s_default_map[7] = MOTOR_HALL_DEFAULT_STEP_MAP;

#define HALL_SLOT0          (0x08006E00u)
#define HALL_SLOT1          (HALL_SLOT0 + FLASH_PAGE_SIZE)
#define HALL_MAGIC          (0x48414C4Cu)
#define HALL_VERSION_V1     (1u)
#define HALL_VERSION_V2     (2u)
/* V2 layout (19 words = 76B, rest of 256B page padded to 0xFFFFFFFF):
   [0]magic [1]=2 [2]seq [3]packed [4]hall_compensation(u16)
   [5..10]ofs_q16[0..5] [11..16]scale_q8[0..5] [17]flags(bit0=comp, bit1=sector_en)
   [18]checksum = sum(w[0..17]) */
#define HALL_REC_V2_WORDS   (19u)

volatile uint8_t  g_hall_learn_en        = (uint8_t)MOTOR_HALL_LEARN_EN;
volatile uint8_t  g_hall_learn_mode      = (uint8_t)MOTOR_HALL_LEARN_MODE;
volatile uint8_t  g_hall_learn_web_dbg   = (uint8_t)MOTOR_HALL_LEARN_WEB_DEBUG;
volatile uint8_t  g_hall_learn_sel_mode  = 0u;
volatile uint8_t  g_hall_learn_cmd       = 0u;
volatile uint8_t  g_hall_learn_phase     = 0u;
volatile uint8_t  g_hall_learn_err       = 0u;
volatile uint8_t  g_hall_learn_laps      = 0u;
volatile uint8_t  g_hall_learn_edges     = 0u;
volatile uint8_t  g_hall_learn_auto_save = (uint8_t)MOTOR_HALL_LEARN_AUTO_SAVE_FL;
volatile uint8_t  g_hall_learn_save_comp = (uint8_t)MOTOR_HALL_LEARN_SAVE_COMP_FL;
volatile int8_t   g_hall_learn_dir       = (int8_t)MOTOR_HALL_LEARN_HAND_DIR;
volatile uint32_t g_hall_learn_packed    = 0u;
volatile uint32_t g_hall_learn_seq_id    = 0u;
volatile int8_t   g_hall_learn_event     = 0;

static uint32_t s_record_seq  = 0u;
static uint32_t s_record_addr = 0u;

/* Sequence collector state */
static uint8_t  s_col_order[6];
static uint8_t  s_col_count = 0u;
static uint8_t  s_col_tpl_ready = 0u;
static uint8_t  s_col_pos = 0u;
static uint16_t s_col_steps = 0u;
static uint8_t  s_col_last = 0u;
static int8_t   s_col_dir_sign = 1;
static uint8_t  s_col_hand_hook = 0u;
static uint32_t s_col_prev_tick = 0u;
static __forceinline uint8_t Hall_IsAdjacent(uint8_t a, uint8_t b)
{
  uint8_t diff = (uint8_t)(a ^ b);
  return ((diff == 1u) || (diff == 2u) || (diff == 4u)) ? 1u : 0u;
}

uint8_t BoardHall_GetStep(uint8_t state)
{
  return ((state >= 1u) && (state <= 6u)) ? s_step_map[state] : 0u;
}

static uint8_t Hall_SequenceValid(uint32_t packed)
{
  uint8_t i, state, previous = 0u, seen = 0u;
  if ((packed & 0xFF000000u) != 0u) return 0u;
  for (i = 0u; i < 6u; i++)
  {
    state = (uint8_t)((packed >> (4u * i)) & 15u);
    if ((state < 1u) || (state > 6u) ||
        ((seen & (1u << state)) != 0u)) return 0u;
    if ((i != 0u) && (Hall_IsAdjacent(previous, state) == 0u)) return 0u;
    seen |= (uint8_t)(1u << state);
    previous = state;
  }
  return Hall_IsAdjacent(previous, (uint8_t)(packed & 15u));
}

uint8_t BoardHall_ValidatePacked(uint32_t packed)
{
  return ((Hall_SequenceValid(packed) != 0u) && ((packed & 15u) == 1u)) ? 1u : 0u;
}

/* Sanity-check sector geometry words [5..10] ofs and [11..16] scale stored in V2 record.
   Rejects historical bad-transient records (e.g. 148deg sectors) so macro defaults survive. */
static uint8_t Hall_GeomWordsValid(const volatile uint32_t *record)
{
  uint8_t i;
  uint32_t sum_w = 0u;
  for (i = 0u; i < 6u; i++)
  {
    uint8_t nx = (uint8_t)((i + 1u < 6u) ? (i + 1u) : 0u);
    uint16_t b0 = (uint16_t)(((uint16_t)i * 10923u) + (uint16_t)record[5u + i]);
    uint16_t b1 = (uint16_t)(((uint16_t)nx * 10923u) + (uint16_t)record[5u + nx]);
    uint16_t w = (uint16_t)(b1 - b0);
    if ((w < 7282u) || (w > 14564u)) return 0u; /* [40.0, 80.0] deg */
    if ((record[11u + i] < 100u) || (record[11u + i] > 420u)) return 0u;
    sum_w += w;
  }
  return (sum_w == 65536u) ? 1u : 0u;
}

static uint8_t Hall_RecordValid(const volatile uint32_t *record)
{
  uint8_t i;
  uint32_t sum = 0u;

  if (record[0] != HALL_MAGIC) return 0u;
  if (BoardHall_ValidatePacked(record[3]) == 0u) return 0u;

  if (record[1] == HALL_VERSION_V1)
  {
    return (record[4] == (record[0] + record[1] + record[2] + record[3])) ? 1u : 0u;
  }
  if (record[1] == HALL_VERSION_V2)
  {
    if ((record[4] & 0xFFFF0000u) != 0u) return 0u;
    for (i = 0u; i < 12u; i++)
    {
      if ((record[5u + i] & 0xFFFF0000u) != 0u) return 0u;
    }
    if ((record[17] & 0xFFFFFFFCu) != 0u) return 0u;
    for (i = 0u; i < 18u; i++)
    {
      sum += record[i];
    }
    return (record[18] == sum) ? 1u : 0u;
  }
  return 0u;
}

static void Hall_Apply(uint32_t packed)
{
  uint8_t i;
  for (i = 0u; i < 6u; i++)
    s_step_map[(packed >> (4u * i)) & 15u] = i;
}

static uint8_t Hall_Load(void)
{
  const volatile uint32_t *a = (const volatile uint32_t *)HALL_SLOT0;
  const volatile uint32_t *b = (const volatile uint32_t *)HALL_SLOT1;
  const volatile uint32_t *latest = 0;
  uint8_t i;

  if (Hall_RecordValid(a) != 0u) latest = a;
  if ((Hall_RecordValid(b) != 0u) &&
      ((latest == 0) || ((int32_t)(b[2] - latest[2]) > 0))) latest = b;

  BoardSpd_ClearHallGeometry(); /* also marks geometry initialized before BoardSpd_Init */
  if (MOTOR_HALL_FLASH_OVERRIDE_EN == 0u)
  {
    /* 手动头文件参数模式：忽略 Flash 自学习槽，仅采用 motor_param.h 中的相序/零偏/扇区宏 */
    g_hall_learn_packed = BoardHall_PackCurrentMap();
    return 0u;
  }
  if (latest != 0)
  {
    s_record_addr = (uint32_t)latest;
    s_record_seq = latest[2];
    g_hall_learn_seq_id = s_record_seq;
    Hall_Apply(latest[3]);
    g_hall_learn_packed = latest[3];
    if ((latest[1] == HALL_VERSION_V2) && ((latest[17] & 1u) != 0u))
    {
      hall_compensation = (int16_t)(uint16_t)latest[4];
      if (Hall_GeomWordsValid(latest) != 0u)
      {
        for (i = 0u; i < 6u; i++)
        {
          hall_step_ofs_q16[i] = (uint16_t)latest[5u + i];
          hall_step_scale_q8[i] = (uint16_t)latest[11u + i];
        }
        hall_step_geom_valid = 1u;
        hall_sector_comp_en = ((latest[17] & 2u) != 0u) ? 1u : 0u;
      }
      /* else: keep macro-default geometry from BoardSpd_ClearHallGeometry() */
    }
    return 1u;
  }
  g_hall_learn_packed = BoardHall_PackCurrentMap();
  return 0u;
}

void BoardHall_ApplyPackedRam(uint32_t packed)
{
  if (BoardHall_ValidatePacked(packed) != 0u)
  {
    Hall_Apply(packed);
    g_hall_learn_packed = packed;
    BoardSpd_ClearHallGeometry();
    BoardSpd_RebuildHallMap();
  }
}

uint32_t BoardHall_PackCurrentMap(void)
{
  uint8_t state_by_step[6];
  uint8_t state, step, i;
  uint32_t packed = 0u;

  for (step = 0u; step < 6u; step++) state_by_step[step] = 0u;
  for (state = 1u; state <= 6u; state++)
  {
    step = s_step_map[state];
    if (step < 6u) state_by_step[step] = state;
  }
  for (i = 0u; i < 6u; i++)
  {
    if (state_by_step[i] == 1u)
    {
      uint8_t k;
      packed = 0u;
      for (k = 0u; k < 6u; k++)
      {
        uint8_t idx = (uint8_t)(i + k);
        if (idx >= 6u) idx -= 6u;
        packed |= (uint32_t)state_by_step[idx] << (4u * k);
      }
      break;
    }
  }
  return packed;
}

uint8_t BoardHall_SaveFlash(uint32_t packed, uint8_t include_comp)
{
  uint32_t record[HALL_REC_V2_WORDS];
  uint32_t target, primask;
  uint8_t i, ok = 1u;
  FLASH_Status status;
  const volatile uint32_t *rd;

  /* Never write internal Flash while the bridge drives: erase/program stalls
     interrupts for tens of ms. Caller must stop the motor first. */
  if (g_board.moe_on != 0u) return 0u;
  if (BoardHall_ValidatePacked(packed) == 0u) return 0u;

  target = (s_record_addr == HALL_SLOT0) ? HALL_SLOT1 : HALL_SLOT0;
  record[0] = HALL_MAGIC;
  record[1] = HALL_VERSION_V2;
  record[2] = s_record_seq + 1u;
  record[3] = packed;
  record[4] = (uint32_t)(uint16_t)hall_compensation;
  for (i = 0u; i < 6u; i++)
  {
    record[5u + i] = (uint32_t)hall_step_ofs_q16[i];
    record[11u + i] = (uint32_t)hall_step_scale_q8[i];
  }
  record[17] = ((include_comp != 0u) ? 1u : 0u) |
               ((hall_sector_comp_en != 0u) ? 2u : 0u);
  record[18] = 0u;
  for (i = 0u; i < 18u; i++) record[18] += record[i];

  primask = __get_PRIMASK();
  __disable_irq();
  FLASH_Trimming();
  status = FLASH_ErasePage(target);
  if (status == FLASH_COMPLETE)
    status = FLASH_ProgramPage(target, record, HALL_REC_V2_WORDS);
  if (status != FLASH_COMPLETE) ok = 0u;
  __set_PRIMASK(primask);

  rd = (const volatile uint32_t *)target;
  if (Hall_RecordValid(rd) == 0u) ok = 0u;
  for (i = 0u; i < HALL_REC_V2_WORDS; i++)
    if (rd[i] != record[i]) ok = 0u;

  if (ok != 0u)
  {
    s_record_seq = record[2];
    s_record_addr = target;
    g_hall_learn_seq_id = s_record_seq;
  }
  return ok;
}

uint8_t BoardHall_LoadFromFlash(void)
{
  uint8_t found = Hall_Load();
  BoardSpd_RebuildHallMap();
  return found;
}

void BoardHall_ApplyDefaultMapRam(void)
{
  uint8_t state, step;
  uint32_t packed = 0u;

  for (step = 0u; step < 6u; step++)
  {
    uint8_t st_at = 1u;
    for (state = 1u; state <= 6u; state++)
      if (s_default_map[state] == step) st_at = state;
    packed |= (uint32_t)st_at << (4u * step);
  }
  BoardHall_ApplyPackedRam(packed);
}

/* ---------------- Sequence collector ---------------- */

void BoardHallCol_SetHandHook(uint8_t enable)
{
  s_col_hand_hook = (enable != 0u) ? 1u : 0u;
}

void BoardHallCol_Reset(uint8_t for_hand)
{
  uint8_t i;
  for (i = 0u; i < 6u; i++) s_col_order[i] = 0u;
  s_col_count = 0u;
  s_col_tpl_ready = 0u;
  s_col_pos = 0u;
  s_col_steps = 0u;
  s_col_last = 0u;
  s_col_prev_tick = 0u;
  s_col_dir_sign = (for_hand != 0u) ? g_hall_learn_dir : (int8_t)1;
  s_col_hand_hook = for_hand;
  g_hall_learn_laps = 0u;
  g_hall_learn_edges = 0u;
  g_hall_learn_event = 0;
}

static uint32_t Col_BuildPacked(void)
{
  uint8_t fwd[6];
  uint8_t k, r = 0u, idx;
  uint32_t packed = 0u;

  if (s_col_dir_sign >= 0)
  {
    for (k = 0u; k < 6u; k++) fwd[k] = s_col_order[k];
  }
  else
  {
    fwd[0] = s_col_order[0];
    for (k = 1u; k < 6u; k++) fwd[k] = s_col_order[6u - k];
  }
  for (k = 0u; k < 6u; k++)
  {
    if (fwd[k] == 1u) { r = k; break; }
  }
  for (k = 0u; k < 6u; k++)
  {
    idx = (uint8_t)(r + k);
    if (idx >= 6u) idx = (uint8_t)(idx - 6u);
    packed |= (uint32_t)fwd[idx] << (4u * k);
  }
  return packed;
}

int8_t BoardHallCol_FeedEdge(uint8_t hall_state, uint32_t now_tick)
{
  uint8_t st = hall_state;
  uint32_t dt;

  if ((st < 1u) || (st > 6u)) return 0;
  if (s_col_last != 0u)
  {
    if (st == s_col_last) return 0;
    dt = now_tick - s_col_prev_tick;
    if (dt < (uint32_t)MOTOR_HALL_LEARN_EDGE_MIN_TICKS)
    {
      return 0; /* bounce closer than min window */
    }
  }

  if (g_hall_learn_edges < 255u) g_hall_learn_edges++;
  s_col_prev_tick = now_tick;
  s_col_last = st;

  if (s_col_tpl_ready == 0u)
  {
    uint8_t i, found = 0u;

    if (s_col_count == 0u)
    {
      s_col_order[0] = st;
      s_col_count = 1u;
      return 0;
    }
    if (st == s_col_order[s_col_count - 1u]) return 0;
    if ((s_col_count >= 2u) && (st == s_col_order[s_col_count - 2u]))
    {
      s_col_count--; /* 1-sector backtrack undo */
      return 0;
    }
    if (Hall_IsAdjacent(s_col_order[s_col_count - 1u], st) == 0u)
    {
      s_col_order[0] = st;
      s_col_count = 1u;
      return 0;
    }
    for (i = 0u; i < s_col_count; i++)
      if (s_col_order[i] == st) { found = 1u; break; }
    if (found == 0u)
    {
      if (s_col_count < 6u) s_col_order[s_col_count++] = st;
      return 0;
    }
    if ((s_col_count == 6u) && (i == 0u) &&
        (Hall_IsAdjacent(s_col_order[5], s_col_order[0]) != 0u))
    {
      uint32_t pv;
      s_col_tpl_ready = 1u;
      s_col_pos = 0u;
      s_col_steps = 0u;
      g_hall_learn_laps = 1u;
      pv = Col_BuildPacked(); /* expose candidate from 1st closed lap for live Web view */
      if (BoardHall_ValidatePacked(pv) != 0u) g_hall_learn_packed = pv;
      return 0;
    }
    s_col_order[0] = st;
    s_col_count = 1u;
    return 0;
  }
  else
  {
    uint8_t next_pos = (uint8_t)(s_col_pos + 1u);
    uint8_t prev_pos = (uint8_t)(s_col_pos + 5u);
    uint32_t need_steps = (uint32_t)6u * (uint32_t)(MOTOR_HALL_LEARN_LAPS - 1u);

    if (next_pos >= 6u) next_pos = 0u;
    if (prev_pos >= 6u) prev_pos = 5u;

    if (st == s_col_order[next_pos])
    {
      s_col_pos = next_pos;
      if (s_col_steps < 60000u) s_col_steps++;
      g_hall_learn_laps = (uint8_t)(1u + (s_col_steps / 6u));
      if ((uint32_t)s_col_steps >= need_steps)
      {
        uint32_t packed = Col_BuildPacked();
        if (BoardHall_ValidatePacked(packed) == 0u)
          return (int8_t)(-HALL_LEARN_ERR_BAD_PACKED);
        g_hall_learn_packed = packed;
        return 1;
      }
      return 0;
    }
    if (st == s_col_order[prev_pos])
    {
      s_col_pos = prev_pos;
      if (s_col_steps > 0u) s_col_steps--;
      g_hall_learn_laps = (uint8_t)(1u + (s_col_steps / 6u));
      return 0;
    }
    if (Hall_IsAdjacent(s_col_order[s_col_pos], st) == 0u)
      return (int8_t)(-HALL_LEARN_ERR_NON_ADJ);
    return (int8_t)(-HALL_LEARN_ERR_SEQ);
  }
}

#if (BOARD_HALL_ENABLE != 0)

#define HALL_U_PIN   GPIO_Pin_1
#define HALL_U_PORT  GPIOF
#define HALL_V_PIN   GPIO_Pin_0
#define HALL_V_PORT  GPIOF
#define HALL_W_PIN   GPIO_Pin_9
#define HALL_W_PORT  GPIOB

#define HALL_BAD_SAMPLES  (3u)

volatile uint8_t  hall_raw_state = 0u;
volatile uint16_t hall_seq_err_cnt = 0u;

static uint8_t s_bad_last = 0u;
static uint8_t s_bad_cnt = 0u;

void BoardHall_Init(void)
{
  GPIO_InitTypeDef gpio;

  Hall_Load();
  g_hall_learn_web_dbg = (uint8_t)MOTOR_HALL_LEARN_WEB_DEBUG; /* keep symbol in image for Web readback */
  g_hall_learn_en      = (uint8_t)MOTOR_HALL_LEARN_EN;

  RCC_AHB2PeriphClockCmd(RCC_AHB2Periph_GPIOB, ENABLE);
  RCC_AHB2PeriphClockCmd(RCC_AHB2Periph_GPIOF, ENABLE);

  gpio.GPIO_Mode = GPIO_Mode_IN;
  gpio.GPIO_Speed = GPIO_Speed_VeryHigh;
  gpio.GPIO_OType = GPIO_OType_PP;
  gpio.GPIO_PuPd = GPIO_PuPd_UP;

  gpio.GPIO_Pin = HALL_U_PIN;
  GPIO_Init(HALL_U_PORT, &gpio);
  gpio.GPIO_Pin = HALL_V_PIN;
  GPIO_Init(HALL_V_PORT, &gpio);
  gpio.GPIO_Pin = HALL_W_PIN;
  GPIO_Init(HALL_W_PORT, &gpio);

  hall_last_edge_tick = g_board.jeoseq_count;
  BoardHall_Poll();
}

void BoardHall_Poll(void)
{
  uint8_t u;
  uint8_t v;
  uint8_t w;
  uint8_t st;
  uint8_t changed = 0u;

  u = ((HALL_U_PORT->IDR & HALL_U_PIN) != 0u) ? 1u : 0u;
  v = ((HALL_V_PORT->IDR & HALL_V_PIN) != 0u) ? 1u : 0u;
  w = ((HALL_W_PORT->IDR & HALL_W_PIN) != 0u) ? 1u : 0u;
  st = (uint8_t)((u << 0) | (v << 1) | (w << 2));
  hall_raw_state = st;

  g_board.hall_u = u;
  g_board.hall_v = v;
  g_board.hall_w = w;

  if (st == g_board.hall_state)
  {
    s_bad_cnt = 0u;
    return;
  }

  if ((st >= 1u) && (st <= 6u) &&
      ((g_board.hall_state == 0u) ||
       (Hall_IsAdjacent(g_board.hall_state, st) != 0u)))
  {
    g_board.hall_state = st;
    g_board.hall_valid = 1u;
    hall_last_edge_tick = g_board.jeoseq_count;
    s_bad_cnt = 0u;
    changed = 1u;
  }
  else
  {
    if (st == s_bad_last)
    {
      if (s_bad_cnt < 255u) s_bad_cnt++;
    }
    else
    {
      s_bad_last = st;
      s_bad_cnt = 1u;
    }
    if (s_bad_cnt < HALL_BAD_SAMPLES) return;

    hall_seq_err_cnt++;
    if ((st >= 1u) && (st <= 6u))
    {
      g_board.hall_state = st;
      g_board.hall_valid = 1u;
      hall_last_edge_tick = g_board.jeoseq_count;
      changed = 1u;
    }
    else
    {
      g_board.hall_valid = 0u;
    }
    s_bad_cnt = 0u;
  }

  if ((changed != 0u) && (s_col_hand_hook != 0u))
  {
    int8_t ev = BoardHallCol_FeedEdge(g_board.hall_state, g_board.jeoseq_count);
    if (ev != 0) g_hall_learn_event = ev;
  }
}

#else

void BoardHall_Init(void) {}
void BoardHall_Poll(void) {}

#endif
