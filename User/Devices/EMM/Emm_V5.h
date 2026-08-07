#ifndef EMM_V5_H
#define EMM_V5_H

#include "main.h"
#include <stdbool.h>

void Emm_V5_En_Control(uint8_t addr, bool state, bool snF);
void Emm_V5_Vel_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, bool snF);

#endif /* EMM_V5_H */
