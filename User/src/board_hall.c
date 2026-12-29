/**
  ******************************************************************************
  * @file    board_hall.c
  * @brief   Hall GPIO + Gray-code validation (QFN32: HU=PF1 HV=PF0 HW=PB9).
  *          Valid one-bit edges pass immediately (no phase lag); 0/7 or
  *          non-adjacent states must persist for HALL_BAD_SAMPLES.
  ******************************************************************************
  */
#include "board_hall.h"
#include "board_cfg.h"
#include "board_ctx.h"
#include "ys32md220.h"

/* PWM tick (g_board.jeoseq_count) of the last accepted Hall edge. A Hall line
   can freeze at a legal state: no new edge arrives but hall_valid stays 1.
   app_stage uses this tick to detect that case. Defined outside the enable
   gate so the symbol always links. */
volatile uint32_t hall_last_edge_tick = 0u;

/* 默认扇区约定：state 1 -> step 0。 */
 uint8_t s_step_map[7] = {0u, 0u, 4u, 5u, 2u, 1u, 3u};
#define HALL_SLOT0       (0x08006E00u)
#define HALL_SLOT1       (HALL_SLOT0 + FLASH_PAGE_SIZE)
#define HALL_MAGIC       (0x48414C4Cu)
#define HALL_VERSION     (1u)
#if (MOTOR_HALL_UART_ONLY != 0)
static uint32_t s_record_seq = 0u;
static uint32_t s_record_addr = 0u;
#endif

static uint8_t Hall_IsAdjacent(uint8_t a, uint8_t b)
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

static uint8_t Hall_RecordValid(const volatile uint32_t *record)
{
  return ((record[0] == HALL_MAGIC) && (record[1] == HALL_VERSION) &&
          (record[4] == (record[0] + record[1] + record[2] + record[3])) &&
          ((record[3] & 15u) == 1u) &&
          (Hall_SequenceValid(record[3]) != 0u)) ? 1u : 0u;
}

static void Hall_Apply(uint32_t packed)
{
  uint8_t i;
  for (i = 0u; i < 6u; i++)
    s_step_map[(packed >> (4u * i)) & 15u] = i;
}

static void Hall_Load(void)
{
  const volatile uint32_t *a = (const volatile uint32_t *)HALL_SLOT0;
  const volatile uint32_t *b = (const volatile uint32_t *)HALL_SLOT1;
  const volatile uint32_t *latest = 0;
  if (Hall_RecordValid(a) != 0u) latest = a;
  if ((Hall_RecordValid(b) != 0u) &&
      ((latest == 0) || ((int32_t)(b[2] - latest[2]) > 0))) latest = b;
  if (latest != 0)
  {
#if (MOTOR_HALL_UART_ONLY != 0)
    s_record_addr = (uint32_t)latest;
    s_record_seq = latest[2];
#endif
    Hall_Apply(latest[3]);
  }
}

#if (MOTOR_HALL_UART_ONLY != 0)
static uint8_t s_learn_order[6];
static uint8_t s_learn_count = 0u;
static uint8_t s_learn_laps = 0u;
static uint8_t s_learn_done = 0u;

static uint8_t Hall_Save(uint32_t packed)
{
  uint32_t record[5];
  uint32_t address = (s_record_addr == HALL_SLOT0) ? HALL_SLOT1 : HALL_SLOT0;
  uint32_t primask = __get_PRIMASK();
  FLASH_Status status;
  uint8_t i, ok = 1u;
  record[0] = HALL_MAGIC;
  record[1] = HALL_VERSION;
  record[2] = s_record_seq + 1u;
  record[3] = packed;
  record[4] = record[0] + record[1] + record[2] + record[3];
  __disable_irq();
  FLASH_Trimming(); /* 按当前 HSI=48MHz 装载时序。 */
  status = FLASH_ErasePage(address);
  if (status == FLASH_COMPLETE)
    status = FLASH_ProgramPage(address, record, 5u);
  if (status != FLASH_COMPLETE) ok = 0u;
  if (Hall_RecordValid((const volatile uint32_t *)address) == 0u) ok = 0u;
  for (i = 0u; i < 5u; i++)
    if (((const volatile uint32_t *)address)[i] != record[i]) ok = 0u;
  if (ok != 0u)
  {
    s_record_seq = record[2];
    s_record_addr = address;
    Hall_Apply(packed);
  }
  __set_PRIMASK(primask);
  return ok;
}

int8_t BoardHall_LearnPoll(uint8_t state)
{
  uint8_t i, start, index;
  uint32_t packed = 0u;
  if (s_learn_done != 0u) return 0;
  if ((state < 1u) || (state > 6u))
  {
    s_learn_count = 0u;
    s_learn_laps = 0u;
    return 0;
  }
  if (s_learn_count == 0u) goto restart;
  if (state == s_learn_order[s_learn_count - 1u]) return 0;
  if (Hall_IsAdjacent(s_learn_order[s_learn_count - 1u], state) == 0u)
    goto restart;
  if ((s_learn_laps != 0u) &&
      (state != s_learn_order[(s_learn_count == 6u) ? 0u : s_learn_count]))
    goto restart;
  if (state == s_learn_order[0])
  {
    if (s_learn_count != 6u) goto restart;
    s_learn_laps++;
    s_learn_count = 1u;
    if (s_learn_laps < 3u) return 0;
    /* 旋转序列：state 1 为 step 0，顺时针 step 递增。 */
    for (start = 0u; s_learn_order[start] != 1u; start++) {}
    for (i = 0u; i < 6u; i++)
    {
      index = (uint8_t)(start + i);
      if (index >= 6u) index -= 6u;
      packed |= (uint32_t)s_learn_order[index] << (4u * i);
    }
    s_learn_done = 1u; /* 每次上电仅尝试保存一次。 */
    return (Hall_Save(packed) != 0u) ? 1 : -1;
  }
  for (i = 0u; i < s_learn_count; i++)
    if (s_learn_order[i] == state) goto restart;
  if (s_learn_count >= 6u) goto restart;
  s_learn_order[s_learn_count++] = state;
  return 0;
restart:
  s_learn_order[0] = state;
  s_learn_count = 1u;
  s_learn_laps = 0u;
  return 0;
}
#endif

#if (BOARD_HALL_ENABLE != 0)

#define HALL_U_PIN   GPIO_Pin_1
#define HALL_U_PORT  GPIOF
#define HALL_V_PIN   GPIO_Pin_0
#define HALL_V_PORT  GPIOF
#define HALL_W_PIN   GPIO_Pin_9
#define HALL_W_PORT  GPIOB

#define HALL_BAD_SAMPLES  (3u)

/* Watch: raw Hall state and persistent Gray/sequence error counter. */
volatile uint8_t  hall_raw_state = 0u;
volatile uint16_t hall_seq_err_cnt = 0u;

static uint8_t s_bad_last = 0u;
static uint8_t s_bad_cnt = 0u;

void BoardHall_Init(void)
{
  GPIO_InitTypeDef gpio;

  Hall_Load();
#if (MOTOR_HALL_UART_ONLY != 0)
  s_learn_count = 0u;
  s_learn_laps = 0u;
  s_learn_done = 0u;
#endif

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

RAM_FN void BoardHall_Poll(void)
{
  uint8_t u;
  uint8_t v;
  uint8_t w;
  uint8_t st;

  u = ((HALL_U_PORT->IDR & HALL_U_PIN) != 0u) ? 1u : 0u;
  v = ((HALL_V_PORT->IDR & HALL_V_PIN) != 0u) ? 1u : 0u;
  w = ((HALL_W_PORT->IDR & HALL_W_PIN) != 0u) ? 1u : 0u;
  st = (uint8_t)((u << 0) | (v << 1) | (w << 2));
  hall_raw_state = st;

  /* atomic-ish raw snapshot for UART */
  g_board.hall_u = u;
  g_board.hall_v = v;
  g_board.hall_w = w;

  if (st == g_board.hall_state)
  {
    s_bad_cnt = 0u;
    return;
  }

  /* A valid one-bit neighbour is a real edge: accept immediately so the
     angle interpolation does not get extra phase lag at high speed. */
  if ((st >= 1u) && (st <= 6u) &&
      ((g_board.hall_state == 0u) ||
       (Hall_IsAdjacent(g_board.hall_state, st) != 0u)))
  {
    g_board.hall_state = st;
    g_board.hall_valid = 1u;
    hall_last_edge_tick = g_board.jeoseq_count;
    s_bad_cnt = 0u;
    return;
  }

  /* 0/7 or a non-adjacent jump: require HALL_BAD_SAMPLES in a row. */
  if (st == s_bad_last)
  {
    if (s_bad_cnt < 255u)
    {
      s_bad_cnt++;
    }
  }
  else
  {
    s_bad_last = st;
    s_bad_cnt = 1u;
  }
  if (s_bad_cnt < HALL_BAD_SAMPLES)
  {
    return;
  }

  hall_seq_err_cnt++;
  if ((st >= 1u) && (st <= 6u))
  {
    /* Persistent valid but non-adjacent: resync, keep closed loop. */
    g_board.hall_state = st;
    g_board.hall_valid = 1u;
    hall_last_edge_tick = g_board.jeoseq_count;
  }
  else
  {
    g_board.hall_valid = 0u;
  }
  s_bad_cnt = 0u;
}

#else

void BoardHall_Init(void) {}
void BoardHall_Poll(void) {}

#endif
