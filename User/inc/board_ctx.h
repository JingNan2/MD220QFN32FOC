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
  /* 按对齐尺寸从大到小排列（4B → 2B → 1B），消除内部对齐空洞：
     原顺序 60B（内部空洞 9B），重排后 52B（仅末尾对齐补齐 3B），字段名与类型不变。 */
  volatile uint32_t systick_ms;
  volatile uint32_t jeoseq_count;
  volatile uint32_t ocp_break_count;
  volatile uint32_t isr_ovf_cnt;  /* sticky count of over-budget ISRs */

  volatile uint16_t udc_raw;
  volatile uint16_t iu_raw;
  volatile uint16_t iv_raw;
  volatile uint16_t iu_offset;
  volatile uint16_t iv_offset;
  volatile int16_t  iu;          /* signed counts after offset */
  volatile int16_t  iv;
  volatile int16_t  iw;
  volatile uint16_t isr_cyc_last;
  volatile uint16_t isr_cyc_max;
  volatile uint16_t tim14_dms;    /* TIM14 counts per 1ms (clock calibration) */
  volatile uint16_t jeo_dms;      /* jeoseq ticks per 1ms (ISR rate, expect 16 @16kHz) */

  volatile uint8_t  ms_flag;     /* set by SysTick, cleared by AppStage_Loop */
  volatile uint8_t  offset_ready;
  volatile uint8_t  hall_u;
  volatile uint8_t  hall_v;
  volatile uint8_t  hall_w;
  volatile uint8_t  hall_state;  /* UVW bits 1..6 valid */
  volatile uint8_t  hall_valid;
  volatile uint8_t  moe_on;
  volatile uint8_t  ocp_latched;
  volatile uint8_t  comp_out;
  volatile uint8_t  isr_ovf;      /* 1 if any ISR exceeded carrier budget */
} BoardCtx_t;

extern BoardCtx_t g_board;

void BoardCtx_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __BOARD_CTX_H */
