#ifndef BUTTON_H
#define BUTTON_H
#include <stdint.h>
#define BUTTON_EVENT_PRESS 0x01U
#define BUTTON_EVENT_HOLD  0x02U
void Button_OnEdge(void);
uint8_t Button_Update(void);
#endif
