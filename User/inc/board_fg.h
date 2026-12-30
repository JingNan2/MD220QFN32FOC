#ifndef __BOARD_FG_H
#define __BOARD_FG_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* FG tachometer square wave output on PB3 (UART1_TX pin, 50% duty, idle high).
   Pos-lock mode (default): phase advances with FOC electrical angle, called at PWM rate.
   Timer mode: half-period timed by TIM3 hardware (ARR preload). */
void BoardFg_Init(void);
void BoardFg_On1ms(void);
void BoardFg_OnPwmAngle(uint16_t angle_q16);
void BoardFg_Tim3IRQHandler(void);

/* Debug / monitoring variables readable over SWD or JLinkScope */
extern volatile uint32_t fg_freq_hz;        /* current target FG frequency in Hz */
extern volatile uint32_t fg_pulses;         /* cumulative FG rising-edge (pulse) count */
extern volatile uint16_t fg_half_ticks;     /* active half-period in timer ticks */
extern volatile uint16_t fg_psc;            /* active TIM3 prescaler (0..65535) */

#ifdef __cplusplus
}
#endif

#endif /* __BOARD_FG_H */
