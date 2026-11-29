#ifndef CBB_HALL_H
#define CBB_HALL_H

#include <stdbool.h>
#include <stdint.h>

void CBB_Hall_Init(void);
float CBB_Hall_GetSpeedKmh(uint32_t now_ms);
uint32_t CBB_Hall_GetPulseCount(void);
void CBB_Hall_IRQHandler(void);

#endif
