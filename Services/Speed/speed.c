#include "speed.h"
#include "../../Drivers/Hall/hall.h"
#include "../../Drivers/Hall/speed_sim.h"

void CBB_Speed_Init(void)
{
    CBB_Hall_Init();
    CBB_SpeedSim_Init();
}

float CBB_Speed_GetKmh(uint32_t now_ms)
{
    CBB_SpeedSim_Update();
    return CBB_Hall_GetSpeedKmh(now_ms);
}
