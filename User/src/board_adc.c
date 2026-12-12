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
#include "app_stage.h"
#include "ys32md220.h"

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

RAM_FN static void Adc_ReadInjected(void)
{
  g_board.udc_raw = (uint16_t)ADC->JDR3;
  g_board.iu_raw = (uint16_t)ADC->JDR4;
  g_board.iv_raw = (uint16_t)ADC->JDR5;
  g_board.jeoseq_count++;
}

RAM_FN static void Adc_UpdateCurrents(void)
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

#if (BOARD_ISR_STATS_ENABLE != 0)
RAM_FN static void Adc_TrackBudget(uint16_t start_tick)
{
  uint16_t cycles;

  cycles = BoardIsrTim_Delta(start_tick, BoardIsrTim_Cnt());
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

RAM_FN void BoardAdc_IRQHandler(void)
{
#if (BOARD_ISR_STATS_ENABLE != 0)
  uint16_t start_tick;
#endif  

  if ((ADC->SR & ADC_FLAG_JEOSEQ) == 0u)
  {
    return;
  }

#if (BOARD_ISR_STATS_ENABLE != 0)
  /* TIM14 free-run @ SYSCLK: 1 count = 1 CPU cycle (~20.8 ns) */
  start_tick = BoardIsrTim_Cnt();
#endif

  Adc_ReadInjected();
  Adc_UpdateCurrents();
  AppStage_OnPwmTick();

  ADC->SR &= ~(uint32_t)(ADC_FLAG_JEOC | ADC_FLAG_JEOSEQ | ADC_FLAG_JSTRT);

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
