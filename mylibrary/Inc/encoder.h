#ifndef __ENCODER_H
#define __ENCODER_H

#include "main.h"

#define ENCODER_DEBOUNCE_MS         5U
#define ENCODER_BUTTON_DEBOUNCE_MS  20U

void Encoder_Init(void);
/* Call every 1 ms. Count changes once per stable A falling edge. */
void Encoder_Update(void);
int32_t Encoder_GetCount(void);
void Encoder_ResetCount(int32_t count);
uint8_t Encoder_GetButtonState(void);
/* Returns 1 once per debounced active-low press and clears the event. */
uint8_t Encoder_GetButtonEvent(void);





#endif
