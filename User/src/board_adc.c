/**
  ******************************************************************************
  * @file    board_adc.c
  * @brief   OPA + ADC injected Udc/Iu/Iv (sealed JSQR). No FOC tick.
  ******************************************************************************
  */
#include "board_adc.h"
#include "board_cfg.h"
#include "board_ctx.h"
#include "board_isrtim.h"
#include "board_il.h"
#include "board_spd.h"
#include "board_fg.h"
#include "app_stage.h"
#include "ys32md220.h"

#if (MOTOR_SNAP_EN != 0)
extern volatile uint8_t hall_raw_state;
extern volatile uint16_t g_dbg_hall_lost_ms;
#endif

#if (BOARD_ADC_OFFSET_SAMPLES != 256u)
#error "BoardAdc_CaptureOffset is hard-wired to 256 samples (>>8)"
#endif

static void BoardAdc_ConfigPins(void)
{
  GPIO_InitTypeDef gpio;

  gpio.GPIO_Mode = GPIO_Mode_AN;
  gpio.GPIO_Speed = GPIO_Speed_VeryHigh;
  gpio.GPIO_OType = GPIO_OType_PP;
  gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
  gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_3 |
                  GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7;
  GPIO_Init(GPIOA, &gpio);

  gpio.GPIO_Pin = GPIO_Pin_1;
  GPIO_Init(GPIOB, &gpio);
}

static void BoardAdc_ConfigAdc(void)
{
  ADC_InitTypeDef adc;

  OPAMP_Cmd(OPAMP1, ENABLE);
  OPAMP_Cmd(OPAMP2, ENABLE);
  VREFBUF_Cmd(ENABLE);

  ADC_StructInit(&adc);
  adc.ClockMode = ADC_ClockMode_PCLK_Div2;
  adc.ADC_ContinuousConvMode = ADC_ContinuousConvMode_OFF;
  adc.ADC_ExternalTrigConvEdge = ADC_ExternalTrigConvEdge_None;
  adc.ADC_DataAlign = ADC_DataAlign_Right;
  adc.ADC_ScanMode = ADC_ScanMode_ON;
  adc.ADC_ExternalTrigInjectedConvEdge = ADC_ExternalTrigInjectedConvEdge_EN;
  adc.ADC_ExternalTrigInjectedConv = ADC_ExternalTrigInjectedConv_T1_TRGO;
  ADC_Init(ADC, &adc);

  ADC->JSQR1 = (BOARD_ADC_INJ_LEN - 1u);
  ADC->JSQR2 = (BOARD_ADC_CH_UDC << 12) |
               (BOARD_ADC_CH_IU << 18) |
               (BOARD_ADC_CH_IV << 24);
  ADC->SMPR = BOARD_ADC_SAMPLETIME;

  ADC_ClearFlag(ADC, ADC_FLAG_JEOC | ADC_FLAG_JEOSEQ | ADC_FLAG_JSTRT);
  ADC_ITConfig(ADC, ADC_IT_JEOSEQ, ENABLE);
  ADC_Cmd(ADC, ENABLE);
  ADC_ExternalTrigInjectedConvCmd(ADC, ENABLE);
}

static void BoardAdc_ConfigIrq(void)
{
  NVIC_InitTypeDef nvic;

  nvic.NVIC_IRQChannel = ADC_COMP_IRQn;
  nvic.NVIC_IRQChannelPriority = BOARD_NVIC_PRIO_ADC;
  nvic.NVIC_IRQChannelCmd = ENABLE;
  NVIC_Init(&nvic);
}

void BoardAdc_Init(void)
{
  g_board.jeoseq_count = 0u;
  g_board.udc_raw = 0u;
  g_board.iu_raw = 0u;
  g_board.iv_raw = 0u;
  g_board.iu_offset = 0u;
  g_board.iv_offset = 0u;
  g_board.offset_ready = 0u;

  RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_OPA1, ENABLE);
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_OPA2, ENABLE);
  RCC_AHB2PeriphClockCmd(RCC_AHB2Periph_GPIOA, ENABLE);
  RCC_AHB2PeriphClockCmd(RCC_AHB2Periph_GPIOB, ENABLE);

  BoardAdc_ConfigPins();
  BoardAdc_ConfigAdc();
  BoardAdc_ConfigIrq();
}

static __forceinline void Adc_ReadInjected(void)
{
  g_board.udc_raw = (uint16_t)ADC->JDR3;
  g_board.iu_raw = (uint16_t)ADC->JDR4;
  g_board.iv_raw = (uint16_t)ADC->JDR5;
  g_board.jeoseq_count++;
}

static __forceinline void Adc_UpdateCurrents(void)
{
  int16_t iu;
  int16_t iv;

  if (g_board.offset_ready == 0u)
  {
    return;
  }
#if (BOARD_CUR_SIGN < 0)
  iu = (int16_t)g_board.iu_raw - (int16_t)g_board.iu_offset;
  iv = (int16_t)g_board.iv_raw - (int16_t)g_board.iv_offset;
#else
  iu = (int16_t)g_board.iu_offset - (int16_t)g_board.iu_raw;
  iv = (int16_t)g_board.iv_offset - (int16_t)g_board.iv_raw;
#endif
  g_board.iu = iu;
  g_board.iv = iv;
  g_board.iw = (int16_t)(-(iu + iv));
}

/* ---- 16 kHz synchronous snapshot buffer (4 ch x 128 int16 = 1024 B ZI) ----
 * Uninitialized on purpose -> stays ZI so 2KB is not copied from Flash.
 * MOTOR_SNAP_EN=0 时整段不编译（含 ISR 采样），彻底释放约 1058B SRAM。 */
#if (MOTOR_SNAP_EN != 0)
volatile int16_t  g_snap_data[BOARD_SNAP_N * BOARD_SNAP_CH];
volatile uint8_t  g_snap_state = BOARD_SNAP_ST_IDLE;
volatile uint8_t  g_snap_cmd = BOARD_SNAP_CMD_NONE;
volatile uint16_t g_snap_src[BOARD_SNAP_CH] = {
  BOARD_SNAP_SRC_IU, BOARD_SNAP_SRC_IV, BOARD_SNAP_SRC_IQ, BOARD_SNAP_SRC_UQ_Q15
};
volatile uint16_t g_snap_decim = 1u;
volatile uint16_t g_snap_pre = 32u;
volatile uint8_t  g_snap_trig_ch = 0u;
volatile uint8_t  g_snap_trig_mode = 0u;
volatile int16_t  g_snap_trig_level = 0;
volatile uint16_t g_snap_wr = 0u;
volatile uint16_t g_snap_filled = 0u;
volatile uint16_t g_snap_post = 0u;
volatile uint16_t g_snap_seq = 0u;

static uint16_t s_snap_div = 0u;
static uint16_t s_snap_post_target = 0u;
static int16_t  s_snap_prev = 0;

static int16_t Snap_ReadSrc(uint16_t src)
{
  switch (src)
  {
    case BOARD_SNAP_SRC_IU:      return g_board.iu;
    case BOARD_SNAP_SRC_IV:      return g_board.iv;
    case BOARD_SNAP_SRC_IW:      return g_board.iw;
    case BOARD_SNAP_SRC_IQ:      return g_il.iq;
    case BOARD_SNAP_SRC_ID:      return g_il.id;
    case BOARD_SNAP_SRC_IQ_REF:  return g_il.iq_ref;
    case BOARD_SNAP_SRC_ID_REF:  return g_il.id_ref;
    case BOARD_SNAP_SRC_UQ_Q15:  return g_il.uq_q15;
    case BOARD_SNAP_SRC_UD_Q15:  return g_il.ud_q15;
    case BOARD_SNAP_SRC_UDC_RAW: return (int16_t)g_board.udc_raw;
    case BOARD_SNAP_SRC_IU_RAW:  return (int16_t)g_board.iu_raw;
    case BOARD_SNAP_SRC_IV_RAW:  return (int16_t)g_board.iv_raw;
    case BOARD_SNAP_SRC_HALL:    return (int16_t)g_board.hall_state;
    case BOARD_SNAP_SRC_HALL_PACK:
      return (int16_t)((uint16_t)hall_raw_state |
                       ((uint16_t)g_board.hall_state << 4) |
                       ((uint16_t)g_board.hall_valid << 8));
    case BOARD_SNAP_SRC_ANGLE_Q16: return (int16_t)dbg_angle_q16;
    case BOARD_SNAP_SRC_SPD_FB:    return (int16_t)g_spd.speed_fb_rpm;
    case BOARD_SNAP_SRC_HALL_LOST_MS: return (int16_t)g_dbg_hall_lost_ms;
    case BOARD_SNAP_SRC_FG:        return ((GPIOB->IDR & GPIO_Pin_3) != 0u) ? 1 : 0;
    default:                     return g_board.iu;
  }
}

static void Snap_IsrTick(void)
{
  uint8_t cmd = g_snap_cmd;
  uint8_t state = g_snap_state;
  uint16_t decim;
  uint16_t wr;
  uint16_t filled;
  uint16_t pre;
  uint16_t tch;
  uint16_t i;
  int16_t v[4];
  int16_t cur;
  int16_t lvl;
  uint8_t fire;

  if (cmd != BOARD_SNAP_CMD_NONE)
  {
    g_snap_cmd = BOARD_SNAP_CMD_NONE;
    if (cmd == BOARD_SNAP_CMD_ARM)
    {
      g_snap_wr = 0u;
      g_snap_filled = 0u;
      g_snap_post = 0u;
      s_snap_div = 0u;
      pre = g_snap_pre;
      if (pre >= BOARD_SNAP_N)
      {
        pre = BOARD_SNAP_N - 1u;
      }
      s_snap_post_target = (uint16_t)(BOARD_SNAP_N - 1u - pre);
      state = BOARD_SNAP_ST_ARMED;
      g_snap_state = state;
      /* initialize previous level for edge trigger on first armed sample */
      tch = (uint16_t)(g_snap_trig_ch & 3u);
      s_snap_prev = Snap_ReadSrc(g_snap_src[tch]);
    }
    else if (cmd == BOARD_SNAP_CMD_FORCE)
    {
      if ((state == BOARD_SNAP_ST_ARMED) || (state == BOARD_SNAP_ST_POST))
      {
        state = BOARD_SNAP_ST_DONE;
        g_snap_state = state;
        g_snap_seq++;
      }
      return;
    }
  }

  if ((state != BOARD_SNAP_ST_ARMED) && (state != BOARD_SNAP_ST_POST))
  {
    return;
  }

  if (s_snap_div > 0u)
  {
    s_snap_div--;
    return;
  }
  decim = g_snap_decim;
  if ((decim == 0u) || (decim > 256u))
  {
    decim = 1u;
  }
  s_snap_div = (uint16_t)(decim - 1u);

  for (i = 0u; i < 4u; i++)
  {
    v[i] = Snap_ReadSrc(g_snap_src[i]);
  }

  wr = g_snap_wr;
  filled = g_snap_filled;
  for (i = 0u; i < 4u; i++)
  {
    g_snap_data[(uint16_t)((wr << 2) + i)] = v[i];
  }
  wr = (uint16_t)((wr + 1u) & BOARD_SNAP_MASK);
  if (filled < BOARD_SNAP_N)
  {
    filled++;
  }
  g_snap_wr = wr;
  g_snap_filled = filled;

  if (state == BOARD_SNAP_ST_ARMED)
  {
    tch = (uint16_t)(g_snap_trig_ch & 3u);
    cur = v[tch];
    lvl = g_snap_trig_level;
    pre = g_snap_pre;
    if (pre >= BOARD_SNAP_N)
    {
      pre = (uint16_t)(BOARD_SNAP_N - 1u);
    }
    fire = 0u;
    if ((uint16_t)(filled - 1u) >= pre)
    {
      switch (g_snap_trig_mode)
      {
        case 0u: fire = 1u; break;                         /* auto */
        case 1u: if ((s_snap_prev < lvl) && (cur >= lvl)) fire = 1u; break; /* rising */
        case 2u: if ((s_snap_prev >= lvl) && (cur < lvl)) fire = 1u; break; /* falling */
        case 3u: if (cur >= lvl) fire = 1u; break;          /* above */
        case 4u: if (cur <= lvl) fire = 1u; break;          /* below */
        default: break;
      }
    }
    s_snap_prev = cur;
    if (fire != 0u)
    {
      g_snap_post = 0u;
      if (s_snap_post_target == 0u)
      {
        g_snap_state = BOARD_SNAP_ST_DONE;
        g_snap_seq++;
      }
      else
      {
        g_snap_state = BOARD_SNAP_ST_POST;
      }
    }
  }
  else /* BOARD_SNAP_ST_POST */
  {
    uint16_t post = (uint16_t)(g_snap_post + 1u);
    g_snap_post = post;
    if (post >= s_snap_post_target)
    {
      g_snap_state = BOARD_SNAP_ST_DONE;
      g_snap_seq++;
    }
  }
}
#endif /* MOTOR_SNAP_EN */

#if (BOARD_ISR_STATS_ENABLE != 0)
static __forceinline void Adc_TrackBudget(uint16_t start_tick)
{
  uint16_t cycles;

  cycles = (uint16_t)((uint16_t)TIM14->CNT - start_tick);
  g_board.isr_cyc_last = cycles;
  if (cycles > g_board.isr_cyc_max)
  {
    g_board.isr_cyc_max = cycles;
  }
  if ((uint32_t)cycles >= (uint32_t)BOARD_ISR_CYC_LIMIT)
  {
    g_board.isr_ovf = 1u;
    if (g_board.isr_ovf_cnt < 0xFFFFFFFFu)
    {
      g_board.isr_ovf_cnt++;
    }
  }
}
#endif

/* ISR 壳层回 Flash 运行：内部调用角度/霍尔任务本就在 Flash，省去 RAM 段与 2 个跨区跳板（省 180B SRAM） */
void BoardAdc_IRQHandler(void)
{
#if (BOARD_ISR_STATS_ENABLE != 0)
  uint16_t start_tick;
#endif  

  if ((ADC->SR & ADC_FLAG_JEOSEQ) == 0u)
  {
    return;
  }

#if (BOARD_ISR_STATS_ENABLE != 0)
  /* TIM14 free-run @ SYSCLK: 1 count = 1 CPU cycle (~20.8 ns)，直接内联读寄存器省函数调用 */
  start_tick = (uint16_t)TIM14->CNT;
#endif

  Adc_ReadInjected();
  /* 读完本拍转换结果后立即清 JEOSEQ 标志：避免长中断尚未结束时下一拍 ADC 完成事件叠加丢失 */
  ADC->SR &= ~(uint32_t)(ADC_FLAG_JEOC | ADC_FLAG_JEOSEQ | ADC_FLAG_JSTRT);
  Adc_UpdateCurrents();
  AppStage_OnPwmTick();

  BoardFg_OnPwmAngle(dbg_angle_q16);
#if (MOTOR_SNAP_EN != 0)
  Snap_IsrTick();
#endif

#if (BOARD_ISR_STATS_ENABLE != 0)
  Adc_TrackBudget(start_tick);
#endif
}

void BoardAdc_CaptureOffset(void)
{
  uint32_t sum_u = 0u;
  uint32_t sum_v = 0u;
  uint32_t c0;
  uint16_t n;

  c0 = g_board.jeoseq_count;
  n = 0u;
  while (n < (uint16_t)BOARD_ADC_OFFSET_SAMPLES)
  {
    if (g_board.jeoseq_count != c0)
    {
      c0 = g_board.jeoseq_count;
      sum_u += g_board.iu_raw;
      sum_v += g_board.iv_raw;
      n++;
    }
  }

  /* 256 samples: >>8 is exact, no runtime division on Cortex-M0 */
  g_board.iu_offset = (uint16_t)(sum_u >> 8);
  g_board.iv_offset = (uint16_t)(sum_v >> 8);
  g_board.offset_ready = 1u;
}
