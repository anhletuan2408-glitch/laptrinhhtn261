#ifndef CBB_SPEED_SIM_H
#define CBB_SPEED_SIM_H

#include <stdint.h>

void CBB_SpeedSim_Init(void);
void CBB_SpeedSim_Update(void);
uint16_t CBB_SpeedSim_ReadPotRaw(void);

#endif
