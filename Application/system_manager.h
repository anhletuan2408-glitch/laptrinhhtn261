#ifndef CBB_SYSTEM_MANAGER_H
#define CBB_SYSTEM_MANAGER_H

#include "app_types.h"

void CBB_SystemManager_Init(void);
void CBB_SystemManager_Task(void *argument);
bool CBB_SystemManager_GetSnapshot(CBB_SystemSnapshot *snapshot);
void CBB_SystemManager_PublishSample(const CBB_SensorSample *sample);
void CBB_SystemManager_IncrementDroppedLogs(void);

#endif
