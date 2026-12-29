#ifndef __BOARD_HALL_H
#define __BOARD_HALL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Hall sequence self-learn phases (g_hall_learn_phase). */
#define HALL_LEARN_PHASE_IDLE    (0u)
#define HALL_LEARN_PHASE_ALIGN   (1u)   /* powered: initial Id align */
#define HALL_LEARN_PHASE_SPIN    (2u)   /* powered: slow open-loop pull */
#define HALL_LEARN_PHASE_HAND    (3u)   /* hand-turn: MOE off, turning by hand */
#define HALL_LEARN_PHASE_SAVE    (4u)   /* writing Flash record */
#define HALL_LEARN_PHASE_DONE    (5u)   /* success (and committed to RAM) */
#define HALL_LEARN_PHASE_FAIL    (6u)   /* failed / aborted, see g_hall_learn_err */
#define HALL_LEARN_PHASE_SECTOR  (7u)   /* seq ok; chained 6-sector width self-learn running (details in g_hall_sec_*) */

/* Self-learn error codes (g_hall_learn_err). */
#define HALL_LEARN_ERR_NONE        (0u)
#define HALL_LEARN_ERR_TIMEOUT     (1u)   /* timeout, too few valid edges/laps */
#define HALL_LEARN_ERR_NON_ADJ     (2u)   /* non-adjacent Hall jump */
#define HALL_LEARN_ERR_SEQ         (3u)   /* sequence broke 3-lap cycle consistency */
#define HALL_LEARN_ERR_FLASH       (4u)   /* Flash erase/program/verify failed */
#define HALL_LEARN_ERR_FAULT       (5u)   /* OCP / OC / Udc / bridge fault abort */
#define HALL_LEARN_ERR_ABORT       (6u)   /* user abort (cmd=0) */
#define HALL_LEARN_ERR_MODE_OFF    (7u)   /* MOTOR_HALL_LEARN_MODE does not support this op */
#define HALL_LEARN_ERR_FLASH_BUSY  (8u)   /* Flash write refused while bridge MOE on */
#define HALL_LEARN_ERR_BAD_PACKED  (9u)   /* packed candidate invalid */
#define HALL_LEARN_ERR_SEC_GEOM    (10u)  /* measured 6-sector widths out of plausible range [40..80] deg */
#define HALL_LEARN_ERR_BUSY        (11u)  /* another self-learn/comp operation is active */

/* g_hall_learn_cmd values (write from jlinkscope / Web UI). */
#define HALL_LEARN_CMD_NONE        (0u)   /* idle; write 0 while learning to abort */
#define HALL_LEARN_CMD_START       (1u)   /* start self-learn (mode by MOTOR_HALL_LEARN_MODE) */
#define HALL_LEARN_CMD_APPLY_RAM   (10u)  /* apply g_hall_learn_packed to RAM (stops motor) */
#define HALL_LEARN_CMD_SAVE_FLASH  (11u)  /* apply RAM + write Flash V2 (stops motor) */
#define HALL_LEARN_CMD_RELOAD_FL   (12u)  /* reload latest valid Flash record into RAM */
#define HALL_LEARN_CMD_DEFAULT_RAM (13u)  /* restore compiled default s_step_map to RAM */

void BoardHall_Init(void);
void BoardHall_Poll(void);
uint8_t BoardHall_GetStep(uint8_t state);

/* Canonical 6-nibble packed order: nibble i = Hall state (1..6) at step i.
   Invariant: state 1 maps to step 0, so nibble 0 == 1. */
uint8_t  BoardHall_ValidatePacked(uint32_t packed);
void     BoardHall_ApplyPackedRam(uint32_t packed);
uint32_t BoardHall_PackCurrentMap(void);
uint8_t  BoardHall_SaveFlash(uint32_t packed, uint8_t include_comp);
uint8_t  BoardHall_LoadFromFlash(void);
void     BoardHall_ApplyDefaultMapRam(void);

/* Sequence collector (shared by powered SPIN and hand-turn). */
int8_t   BoardHallCol_FeedEdge(uint8_t hall_state, uint32_t now_tick);
void     BoardHallCol_Reset(uint8_t for_hand);
void     BoardHallCol_SetHandHook(uint8_t enable);

extern uint8_t s_step_map[7]; /* index = hall_state 1..6 -> step 0..5 */
extern volatile uint8_t  g_hall_learn_en;        /* MOTOR_HALL_LEARN_EN master switch: 1=enabled, 0=disabled */
extern volatile uint8_t  g_hall_learn_mode;       /* MOTOR_HALL_LEARN_MODE compile-time mode */
extern volatile uint8_t  g_hall_learn_web_dbg;     /* MOTOR_HALL_LEARN_WEB_DEBUG: 1=Web manual start, 0=auto on power-up */
extern volatile uint8_t  g_hall_learn_sel_mode;    /* per-run mode override from Web: 0=use g_hall_learn_mode, 1=hand, 2=powered */
extern volatile uint8_t  g_hall_learn_cmd;
extern volatile uint8_t  g_hall_learn_phase;
extern volatile uint8_t  g_hall_learn_err;
extern volatile uint8_t  g_hall_learn_laps;
extern volatile uint8_t  g_hall_learn_edges;
extern volatile uint8_t  g_hall_learn_auto_save;  /* 1=auto save Flash on learn success */
extern volatile uint8_t  g_hall_learn_save_comp;  /* 1=Flash record also saves compensation params */
extern volatile int8_t   g_hall_learn_dir;        /* hand-turn: +1 hand direction = forward, -1 = reverse */
extern volatile uint32_t g_hall_learn_packed;
extern volatile uint32_t g_hall_learn_seq_id;     /* latest saved/loaded Flash record sequence */
extern volatile int8_t   g_hall_learn_event;      /* internal 1ms event channel from edge collector */

/* g_board.jeoseq_count at the last accepted Hall edge (stale = frozen Hall). */
extern volatile uint32_t hall_last_edge_tick;

#ifdef __cplusplus
}
#endif

#endif /* __BOARD_HALL_H */
