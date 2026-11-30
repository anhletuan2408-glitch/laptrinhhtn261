#include "sensor_task.h"

#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "integration_port.h"
#include "system_manager.h"
#include "../OS/queues.h"
#include "../OS/health_monitor.h"
#include "../OS/system_events.h"

#define CBB_SENSOR_PERIOD_MS          100U
#define CBB_SENSOR_FAILURE_LIMIT        3U

static void send_sensor_status(CBB_SystemMessageType type)
{
    CBB_SystemMessage message;
    memset(&message, 0, sizeof(message));
    message.type = type;
    (void)CBB_Queues_SendMessage(&message, pdMS_TO_TICKS(20U));
}

void CBB_Sensor_Task(void *argument)
{
    CBB_SensorSample sample;
    CBB_DetectedEvent detected;
    CBB_LogRecord record;
    CBB_SystemMessage message;
    TickType_t wake = xTaskGetTickCount();
    uint8_t failures = 0U;
    bool fault_reported = false;
    CBB_EventType telemetry_event;
    EventBits_t bits;
    (void)argument;

    for (;;) {
        CBB_Port_ProcessTelemetryCommands();
        if (CBB_Port_ReadSensorSample(&sample)) {
            telemetry_event = CBB_EVENT_NONE;
            if (fault_reported) {
                send_sensor_status(CBB_MSG_SENSOR_RECOVERED);
                fault_reported = false;
            }
            failures = 0U;
            CBB_SystemManager_PublishSample(&sample);

            if (CBB_Port_DetectEvent(&sample, &detected)) {
                telemetry_event = detected.type;
                memset(&message, 0, sizeof(message));
                message.type = CBB_MSG_EVENT_DETECTED;
                message.event = detected;
                (void)CBB_Queues_SendMessage(&message, pdMS_TO_TICKS(5U));
            }

            /* When recording is active, LoggerTask exclusively owns USART2 TX
             * and streams queued CSV rows to the PC with zero bus contention.
             * When idle, stream live preview telemetry directly to the PC dashboard. */
            bits = xEventGroupGetBits(g_cbb_event_group);
            if ((bits & CBB_EVT_RECORDING) != 0U) {
                record.kind = (telemetry_event == CBB_EVENT_NONE) ?
                              CBB_LOG_RECORD_SAMPLE : CBB_LOG_RECORD_EVENT;
                record.sample = sample;
                record.event = telemetry_event;
                if (CBB_Queues_SendLog(&record, 0U) != pdPASS)
                    CBB_SystemManager_IncrementDroppedLogs();
            } else if ((bits & CBB_EVT_STOPPING) == 0U) {
                CBB_Port_StreamTelemetry(&sample, telemetry_event);
            }
        } else if (++failures >= CBB_SENSOR_FAILURE_LIMIT && !fault_reported) {
            send_sensor_status(CBB_MSG_SENSOR_FAULT);
            fault_reported = true;
        }
        CBB_Health_Mark(CBB_HEALTH_SENSOR);
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(CBB_SENSOR_PERIOD_MS));
    }
}
