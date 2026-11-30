#ifndef CBB_HEALTH_MONITOR_H
#define CBB_HEALTH_MONITOR_H

#include <stdbool.h>
#include "FreeRTOS.h"
#include "event_groups.h"

#define CBB_HEALTH_SENSOR  (1U << 0)
#define CBB_HEALTH_LOGGER  (1U << 1)
#define CBB_HEALTH_HMI     (1U << 2)
#define CBB_HEALTH_ALL     (CBB_HEALTH_SENSOR | CBB_HEALTH_LOGGER | CBB_HEALTH_HMI)

extern EventGroupHandle_t g_cbb_health_event_group;

BaseType_t CBB_Health_Init(void);
void CBB_Health_StartWatchdog(void);
void CBB_Health_Mark(EventBits_t task_bit);
bool CBB_Health_CheckAndRefresh(void);

#endif
