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

void BoardAdc_Init(void)
{
  GPIO_InitTypeDef gpio;
  ADC_InitTypeDef adc;
  NVIC_InitTypeDef nvic;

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

  gpio.GPIO_Mode = GPIO_Mode_AN;
  gpio.GPIO_Speed = GPIO_Speed_VeryHigh;
  gpio.GPIO_OType = GPIO_OType_PP;
  gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
#if (BOARD_QFN32 != 0)
  gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_3 |
                  GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7;
#else
  gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_2 | GPIO_Pin_3 |
                  GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7;
#endif
  GPIO_Init(GPIOA, &gpio);

  gpio.GPIO_Pin = GPIO_Pin_1;
  GPIO_Init(GPIOB, &gpio);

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

  nvic.NVIC_IRQChannel = ADC_COMP_IRQn;
  nvic.NVIC_IRQChannelPriority = BOARD_NVIC_PRIO_ADC;
  nvic.NVIC_IRQChannelCmd = ENABLE;
  NVIC_Init(&nvic);
}

RAM_FN void BoardAdc_IRQHandler(void)
{
  if ((ADC->SR & ADC_FLAG_JEOSEQ) != 0u)
  {
    uint16_t t0;
    uint16_t cyc;
    int16_t iu;
    int16_t iv;

    /* TIM14 free-run @ SYSCLK: 1 count = 1 CPU cycle (~20.8ns) */
    t0 = BoardIsrTim_Cnt();

    g_board.udc_raw = (uint16_t)ADC->JDR3;
    g_board.iu_raw = (uint16_t)ADC->JDR4;
    g_board.iv_raw = (uint16_t)ADC->JDR5;
    g_board.jeoseq_count++;

    if (g_board.offset_ready != 0u)
    {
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

    AppStage_OnPwmTick();

    ADC->SR &= ~(uint32_t)(ADC_FLAG_JEOC | ADC_FLAG_JEOSEQ | ADC_FLAG_JSTRT);

    cyc = BoardIsrTim_Delta(t0, BoardIsrTim_Cnt());
    g_board.isr_cyc_last = cyc;
    if (cyc > g_board.isr_cyc_max)
    {
      g_board.isr_cyc_max = cyc;
    }
    if ((uint32_t)cyc >= (uint32_t)BOARD_ISR_CYC_LIMIT)
    {
      g_board.isr_ovf = 1u;
      if (g_board.isr_ovf_cnt < 0xFFFFFFFFu)
      {
        g_board.isr_ovf_cnt++;
      }
    }
  }
}

void BoardAdc_CaptureOffset(uint16_t samples)
{
  uint32_t sum_u = 0u;
  uint32_t sum_v = 0u;
  uint32_t c0;
  uint16_t n;

  if (samples == 0u)
  {
    samples = BOARD_ADC_OFFSET_SAMPLES;
  }

  c0 = g_board.jeoseq_count;
  n = 0u;
  while (n < samples)
  {
    if (g_board.jeoseq_count != c0)
    {
      c0 = g_board.jeoseq_count;
      sum_u += g_board.iu_raw;
      sum_v += g_board.iv_raw;
      n++;
    }
  }

  g_board.iu_offset = (uint16_t)(sum_u / samples);
  g_board.iv_offset = (uint16_t)(sum_v / samples);
  g_board.offset_ready = 1u;
}
