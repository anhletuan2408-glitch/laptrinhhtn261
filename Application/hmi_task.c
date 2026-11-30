#include "hmi_task.h"

#include "FreeRTOS.h"
#include "task.h"
#include "integration_port.h"
#include "system_manager.h"
#include "../OS/queues.h"
#include "../OS/health_monitor.h"

#define CBB_BUTTON_POLL_MS      20U
#define CBB_DISPLAY_REFRESH_MS 200U

void CBB_HMI_Task(void *argument)
{
    TickType_t wake = xTaskGetTickCount();
    TickType_t last_render = 0U;
    CBB_CommandType command;
    CBB_SystemSnapshot snapshot;
    (void)argument;

    for (;;) {
        command = CBB_Port_ReadButtonCommand();
        if (command != CBB_CMD_NONE)
            (void)CBB_Queues_SendCommand(command, 0U);

        if ((xTaskGetTickCount() - last_render) >=
            pdMS_TO_TICKS(CBB_DISPLAY_REFRESH_MS)) {
            if (CBB_SystemManager_GetSnapshot(&snapshot))
                CBB_Port_RenderDisplay(&snapshot);
            last_render = xTaskGetTickCount();
        }
        CBB_Health_Mark(CBB_HEALTH_HMI);
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(CBB_BUTTON_POLL_MS));
    }
}
