#ifndef __LED_H
#define __LED_H


#include "stm32f4xx_hal.h"


void Led_ON(void);
void Led_OFF(void);
void Led_Twink(uint32_t gap_ms);

#endif
