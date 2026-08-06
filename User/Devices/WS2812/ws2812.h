#ifndef WS2812_H
#define WS2812_H
#include "main.h"
void ws2812_init(void);
void ws2812_task(void);
void Beep_Init(void);
void Beep_Play(uint16_t duration_ms);
void Beep_Task(void);
#endif
