#ifndef CBB_SYSTEM_EVENTS_H
#define CBB_SYSTEM_EVENTS_H

#include "FreeRTOS.h"
#include "event_groups.h"

#define CBB_EVT_RECORDING       (1U << 0)
#define CBB_EVT_ALARM_ACTIVE    (1U << 1)
#define CBB_EVT_SENSOR_FAULT    (1U << 2)
#define CBB_EVT_LOGGER_FAULT    (1U << 3)
#define CBB_EVT_STOPPING        (1U << 4)
#define CBB_EVT_STARTING        (1UL << 5U)

extern EventGroupHandle_t g_cbb_event_group;

BaseType_t CBB_SystemEvents_Init(void);

#endif
