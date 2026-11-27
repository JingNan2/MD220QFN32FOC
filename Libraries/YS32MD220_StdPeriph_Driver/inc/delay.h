#ifndef __delay_h__
	#define __delay_h__
    
#include "ys32md220.h"

#define  Delay_US  DelayUS
#define  Delay_MS  DelayMS 

void DelayUS(uint32_t us);
void DelayMS(uint32_t ms);
	
#endif
