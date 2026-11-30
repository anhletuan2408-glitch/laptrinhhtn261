#include "os_init.h"

#include "FreeRTOS.h"
#include "task.h"
#include "os_config.h"
#include "health_monitor.h"
#include "queues.h"
#include "system_events.h"
#include "../Application/hmi_task.h"
#include "../Application/integration_port.h"
#include "../Application/logger_task.h"
#include "../Application/sensor_task.h"
#include "../Application/system_manager.h"

bool CBB_OS_Init(void)
{
    if ((CBB_Queues_Init() != pdPASS) ||
        (CBB_SystemEvents_Init() != pdPASS) ||
        (CBB_Health_Init() != pdPASS) ||
        !CBB_Port_Init()) {
        return false;
    }
    CBB_SystemManager_Init();
    if (xTaskCreate(CBB_SystemManager_Task, "manager",
                    CBB_STACK_MANAGER_WORDS, NULL, CBB_PRIO_MANAGER,
                    NULL) != pdPASS) return false;
    if (xTaskCreate(CBB_Sensor_Task, "sensor", CBB_STACK_SENSOR_WORDS,
                    NULL, CBB_PRIO_SENSOR, NULL) != pdPASS) return false;
    if (xTaskCreate(CBB_Logger_Task, "logger", CBB_STACK_LOGGER_WORDS,
                    NULL, CBB_PRIO_LOGGER, NULL) != pdPASS) return false;
    if (xTaskCreate(CBB_HMI_Task, "hmi", CBB_STACK_HMI_WORDS,
                    NULL, CBB_PRIO_HMI, NULL) != pdPASS) return false;
    return true;
}

void CBB_OS_Start(void)
{
    vTaskStartScheduler();
    for (;;) { }
}
