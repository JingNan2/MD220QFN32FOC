#ifndef __APP_STAGE_H
#define __APP_STAGE_H

#include <stdint.h>
#include "board_cfg.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Unified fault code (mirrors the official mcFaultType idea).
   fault_code = latest latched fault, fault_flags = history bitmask. */
typedef enum
{
  FAULT_NONE = 0,
  FAULT_OCP_HW,     /* COMP -> TIM1 break latched */
  FAULT_OCP_SW,     /* 1 ms software overcurrent */
  FAULT_HALL_LOST,  /* Hall edge timeout / invalid state */
  FAULT_ISR_OVF,    /* ADC ISR exceeded PWM budget */
  FAULT_RETRY_LIMIT,/* too many OCP re-enable attempts */
  FAULT_OVP,        /* reserved (not implemented on this board) */
  FAULT_LVP,        /* reserved */
  FAULT_STALL,      /* 堵转保护 */
  FAULT_PHASE_LOSS  /* 缺相保护（1 相断开或 2/3 相全断） */
} FaultCode_t;

extern volatile uint8_t  fault_code;
extern volatile uint16_t fault_flags;
/* 缺相保护观测：ms=当前连续满足窗口计数（动作后保持窗口值），phase=0 U相 / 1 V相 / 2 W相 / 3 多相全断近零电流 / 0xFF 无 */
extern volatile uint16_t phase_loss_ms;
extern volatile uint8_t  phase_loss_phase;

/* 角度源/模式：0=正常霍尔启动，1=模拟角度 Iq 强拖校准（启动时锁存）。 */
extern volatile uint8_t  angle_mode;
/* 校准模拟角度转速（机械 rpm，绝对值 1..1000，Watch 可实时修改）。 */
extern volatile int16_t  cal_rpm;
/* 校准观测变量（仅校准模式刷新）。 */
extern volatile uint8_t  cal_result;
extern volatile uint16_t cal_ms;
extern volatile uint16_t cal_sim_angle_q16;
extern volatile uint16_t cal_hall_angle_q16;
extern volatile int16_t  cal_angle_diff_q16;
extern volatile int16_t  cal_edge_diff_q16;
extern volatile int16_t  cal_zero_coarse_q16;
extern volatile int8_t   cal_hall_dir;
extern volatile uint16_t cal_hall_edges;
extern volatile int16_t  cal_iq_ref;
extern volatile uint8_t  cal_dir_mismatch;

/* 正常模式角度观测（每个 PWM 周期刷新，Q16 电角度）。 */
extern volatile uint16_t dbg_angle_q16;
extern volatile uint16_t dbg_hall_raw_q16;
extern volatile uint16_t dbg_hall_angle_q16;

void AppStage_Init(void);
void AppStage_On1ms(void);
void AppStage_OnPwmTick(void);
void AppStage_Loop(void);

#ifdef __cplusplus
}
#endif

#endif
