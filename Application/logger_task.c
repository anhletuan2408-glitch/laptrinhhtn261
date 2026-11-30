#include "logger_task.h"

#include <string.h>
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "integration_port.h"
#include "../OS/queues.h"
#include "../OS/health_monitor.h"

static void notify(CBB_SystemMessageType type)
{
    CBB_SystemMessage message;
    memset(&message, 0, sizeof(message));
    message.type = type;
    /* Logger state transitions are critical: dropping LOGGER_STOPPED would
     * leave the manager in STOPPING even though the file is already closed. */
    (void)CBB_Queues_SendMessage(&message, portMAX_DELAY);
}

static bool drain_and_close(void)
{
    CBB_LogRecord record;
    bool ok = true;
    while (xQueueReceive(g_cbb_log_queue, &record, 0U) == pdPASS) {
        CBB_Health_Mark(CBB_HEALTH_LOGGER);
        if (!CBB_Port_LoggerWrite(&record)) {
            ok = false;
            break;
        }
    }
    if (!CBB_Port_LoggerFlush()) ok = false;
    if (!CBB_Port_LoggerClose()) ok = false;
    return ok;
}

void CBB_Logger_Task(void *argument)
{
    CBB_LoggerControl control;
    CBB_LogRecord record;
    bool open = false;
    (void)argument;

    for (;;) {
        if (xQueueReceive(g_cbb_logger_control_queue, &control,
                          pdMS_TO_TICKS(20U)) == pdPASS) {
            if ((control == CBB_LOG_CTRL_START) && !open) {
                xQueueReset(g_cbb_log_queue);
                if (CBB_Port_LoggerOpen(CBB_Port_GetTimestampMs())) {
                    open = true;
                    notify(CBB_MSG_LOGGER_STARTED);
                } else {
                    notify(CBB_MSG_LOGGER_FAULT);
                }
            } else if ((control == CBB_LOG_CTRL_STOP) && open) {
                open = false;
                notify(drain_and_close() ? CBB_MSG_LOGGER_STOPPED :
                                           CBB_MSG_LOGGER_FAULT);
            } else if ((control == CBB_LOG_CTRL_FLUSH) && open &&
                       !CBB_Port_LoggerFlush()) {
                notify(CBB_MSG_LOGGER_FAULT);
            }
        }

        while (open &&
               (xQueueReceive(g_cbb_log_queue, &record, 0U) == pdPASS)) {
            if (!CBB_Port_LoggerWrite(&record)) {
                open = false;
                (void)CBB_Port_LoggerClose();
                notify(CBB_MSG_LOGGER_FAULT);
                break;
            }
        }
        CBB_Health_Mark(CBB_HEALTH_LOGGER);
    }
}
