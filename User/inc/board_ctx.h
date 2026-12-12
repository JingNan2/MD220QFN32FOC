/**
  ******************************************************************************
  * @file    board_ctx.h
  * @brief   Shared board telemetry / fault (no FOC algorithm).
  ******************************************************************************
  */
#ifndef __BOARD_CTX_H
#define __BOARD_CTX_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  volatile uint32_t systick_ms;
  volatile uint8_t  ms_flag;     /* set by SysTick, cleared by AppStage_Loop */
  volatile uint32_t jeoseq_count;
  volatile uint16_t udc_raw;
  volatile uint16_t iu_raw;
  volatile uint16_t iv_raw;
  volatile uint16_t iu_offset;
  volatile uint16_t iv_offset;
  volatile uint8_t  offset_ready;
  volatile int16_t  iu;          /* signed counts after offset */
  volatile int16_t  iv;
  volatile int16_t  iw;
  volatile uint8_t  hall_u;
  volatile uint8_t  hall_v;
  volatile uint8_t  hall_w;
  volatile uint8_t  hall_state;  /* UVW bits 1..6 valid */
  volatile uint8_t  hall_valid;
  volatile uint8_t  moe_on;
  volatile uint8_t  ocp_latched;
  volatile uint32_t ocp_break_count;
  volatile uint8_t  comp_out;
  volatile uint16_t isr_cyc_last;
  volatile uint16_t isr_cyc_max;
  volatile uint16_t isr_cyc_hall; /* max cycles: hall poll + edge + angle */
  volatile uint16_t isr_cyc_il;   /* max cycles: IdCmd+IqCmd+BoardIl_Step */
  volatile uint16_t tim14_dms;    /* TIM14 counts per 1ms (clock calibration) */
  volatile uint16_t jeo_dms;      /* jeoseq ticks per 1ms (ISR rate, expect 8) */
  volatile uint8_t  isr_ovf;      /* 1 if any ISR exceeded carrier budget */
  volatile uint32_t isr_ovf_cnt;  /* sticky count of over-budget ISRs */
} BoardCtx_t;

extern BoardCtx_t g_board;

void BoardCtx_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __BOARD_CTX_H */
