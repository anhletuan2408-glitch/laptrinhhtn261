#ifndef CBB_TELEMETRY_H
#define CBB_TELEMETRY_H

#include "../../Application/app_types.h"

void CBB_Telemetry_Init(void);
void CBB_Telemetry_Publish(const CBB_SensorSample *sample,
                           CBB_EventType event);
bool CBB_Telemetry_PollTimeCommand(CBB_DateTime *datetime);

#endif
