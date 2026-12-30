#ifndef __BOARD_ADC_H
#define __BOARD_ADC_H

#include <stdint.h>
#include "motor_param.h"

#ifdef __cplusplus
extern "C" {
#endif

void BoardAdc_Init(void);
void BoardAdc_IRQHandler(void);
void BoardAdc_CaptureOffset(void);

/* 16 kHz ADC-ISR synchronous snapshot recorder (4 channels x 128 points = 1KB).
 * Host writes config -> g_snap_cmd=1 (arm). ISR fills ring, triggers, stops at
 * g_snap_state=3. Read g_snap_data[] in one block, unwrap ring with g_snap_wr /
 * g_snap_filled, trigger sample index = g_snap_filled - 1 - g_snap_post.
 * Window at decim=1 is 8ms (16ms at decim=2, 32ms at decim=4). */
#define BOARD_SNAP_N            (128u)
#define BOARD_SNAP_CH           (4u)
#define BOARD_SNAP_MASK         (BOARD_SNAP_N - 1u)

/* g_snap_cmd values written by host */
#define BOARD_SNAP_CMD_NONE     (0u)
#define BOARD_SNAP_CMD_ARM      (1u)  /* reset ring and arm trigger */
#define BOARD_SNAP_CMD_FORCE    (2u)  /* freeze ring immediately (timeout/stop) */

/* g_snap_state values set by firmware */
#define BOARD_SNAP_ST_IDLE      (0u)
#define BOARD_SNAP_ST_ARMED     (1u)  /* filling pre-trigger / waiting trigger */
#define BOARD_SNAP_ST_POST      (2u)  /* triggered, filling post samples */
#define BOARD_SNAP_ST_DONE      (3u)  /* frozen, ready to read */

/* channel source IDs for g_snap_src[0..3] */
#define BOARD_SNAP_SRC_IU       (0u)  /* offset-subtracted phase U current (counts) */
#define BOARD_SNAP_SRC_IV       (1u)
#define BOARD_SNAP_SRC_IW       (2u)
#define BOARD_SNAP_SRC_IQ       (3u)
#define BOARD_SNAP_SRC_ID       (4u)
#define BOARD_SNAP_SRC_IQ_REF   (5u)
#define BOARD_SNAP_SRC_ID_REF   (6u)
#define BOARD_SNAP_SRC_UQ_Q15   (7u)
#define BOARD_SNAP_SRC_UD_Q15   (8u)
#define BOARD_SNAP_SRC_UDC_RAW  (9u)  /* raw Udc ADC code (0..4095) */
#define BOARD_SNAP_SRC_IU_RAW   (10u) /* raw phase U ADC code before offset */
#define BOARD_SNAP_SRC_IV_RAW   (11u)
#define BOARD_SNAP_SRC_HALL     (12u) /* hall_state 1..6 */
#define BOARD_SNAP_SRC_HALL_PACK (13u) /* bit0..2 raw GPIO hall, bit4..6 accepted hall_state, bit8 hall_valid */
#define BOARD_SNAP_SRC_ANGLE_Q16 (14u) /* control electrical angle q16 (dbg_angle_q16) */
#define BOARD_SNAP_SRC_SPD_FB    (15u) /* filtered speed feedback rpm (g_spd.speed_fb_rpm) */
#define BOARD_SNAP_SRC_HALL_LOST_MS (16u) /* g_dbg_hall_lost_ms 1ms confirm counter */
#define BOARD_SNAP_SRC_FG           (17u) /* FG output pin level on PB3 (0 or 1) */

/* 快照开关统一在 motor_param.h 的 MOTOR_SNAP_EN 配置：0=不定义任何快照变量 */
#if (MOTOR_SNAP_EN != 0)
extern volatile int16_t  g_snap_data[BOARD_SNAP_N * BOARD_SNAP_CH];
extern volatile uint8_t  g_snap_state;
extern volatile uint8_t  g_snap_cmd;
extern volatile uint16_t g_snap_src[BOARD_SNAP_CH];
extern volatile uint16_t g_snap_decim;
extern volatile uint16_t g_snap_pre;
extern volatile uint8_t  g_snap_trig_ch;
extern volatile uint8_t  g_snap_trig_mode;
extern volatile int16_t  g_snap_trig_level;
extern volatile uint16_t g_snap_wr;
extern volatile uint16_t g_snap_filled;
extern volatile uint16_t g_snap_post;
extern volatile uint16_t g_snap_seq;
#endif

#ifdef __cplusplus
}
#endif

#endif /* __BOARD_ADC_H */
