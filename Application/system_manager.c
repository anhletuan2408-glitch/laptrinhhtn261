#include "system_manager.h"

#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "integration_port.h"
#include "../Core/board_config.h"
#include "../OS/queues.h"
#include "../OS/health_monitor.h"
#include "../OS/system_events.h"

#define CBB_MANAGER_PERIOD_MS       20U
#define CBB_ALARM_HOLD_MS         2000U

static CBB_SystemSnapshot s_snapshot;

static void snapshot_lock(void)
{
    (void)xSemaphoreTake(g_cbb_state_mutex, portMAX_DELAY);
}

static void snapshot_unlock(void)
{
    (void)xSemaphoreGive(g_cbb_state_mutex);
}

static void set_state(CBB_SystemState state)
{
    EventBits_t bits = xEventGroupGetBits(g_cbb_event_group);
    snapshot_lock();
    s_snapshot.state = state;
    s_snapshot.recording = (bits & CBB_EVT_RECORDING) != 0U;
    snapshot_unlock();
}

bool CBB_SystemManager_GetSnapshot(CBB_SystemSnapshot *snapshot)
{
    if ((snapshot == NULL) || (g_cbb_state_mutex == NULL)) {
        return false;
    }
    snapshot_lock();
    *snapshot = s_snapshot;
    snapshot_unlock();
    return true;
}

void CBB_SystemManager_PublishSample(const CBB_SensorSample *sample)
{
    if ((sample == NULL) || (g_cbb_state_mutex == NULL)) {
        return;
    }
    snapshot_lock();
    s_snapshot.latest_sample = *sample;
    s_snapshot.sensor_ok = true;
    snapshot_unlock();
}

void CBB_SystemManager_IncrementDroppedLogs(void)
{
    snapshot_lock();
    s_snapshot.dropped_log_records++;
    snapshot_unlock();
}

static void post_manual_mark(void)
{
    CBB_SystemSnapshot current;
    CBB_LogRecord record;
    EventBits_t bits = xEventGroupGetBits(g_cbb_event_group);

    if (!CBB_SystemManager_GetSnapshot(&current)) {
        return;
    }
    if ((bits & CBB_EVT_RECORDING) != 0U) {
        memset(&record, 0, sizeof(record));
        record.kind = CBB_LOG_RECORD_EVENT;
        record.event = CBB_EVENT_MANUAL_MARK;
        record.sample = current.latest_sample;
        record.sample.timestamp_ms = CBB_Port_GetTimestampMs();
        if (CBB_Queues_SendLog(&record, 0U) != pdPASS) {
            CBB_SystemManager_IncrementDroppedLogs();
        }
    } else {
        CBB_Port_QueueTelemetryEvent(CBB_EVENT_MANUAL_MARK);
    }
}

static void handle_command(CBB_CommandType command, TickType_t *alarm_deadline)
{
    CBB_LoggerControl logger_command;
    CBB_SystemState state;
    EventBits_t bits;

    snapshot_lock();
    state = s_snapshot.state;
    snapshot_unlock();

    switch (command) {
    case CBB_CMD_START_RECORDING:
        if (state == CBB_STATE_IDLE) {
            logger_command = CBB_LOG_CTRL_START;
            if (xQueueSend(g_cbb_logger_control_queue, &logger_command,
                           pdMS_TO_TICKS(20U)) == pdPASS) {
                set_state(CBB_STATE_STARTING);
            }
        }
        break;

    case CBB_CMD_SILENCE_ALARM:
        /* Silence buzzer immediately WITHOUT interrupting active PC CSV recording. */
        CBB_Port_SetAlarm(false);
        xEventGroupClearBits(g_cbb_event_group, CBB_EVT_ALARM_ACTIVE);
        if (alarm_deadline != NULL) *alarm_deadline = 0U;
        if (state == CBB_STATE_ALARM) {
            bits = xEventGroupGetBits(g_cbb_event_group);
            if ((bits & CBB_EVT_RECORDING) != 0U)
                set_state(CBB_STATE_RECORDING);
            else
                set_state(CBB_STATE_IDLE);
        }
        break;

    case CBB_CMD_STOP_RECORDING:
        bits = xEventGroupGetBits(g_cbb_event_group);
        if ((bits & CBB_EVT_ALARM_ACTIVE) != 0U) {
            CBB_Port_SetAlarm(false);
            xEventGroupClearBits(g_cbb_event_group, CBB_EVT_ALARM_ACTIVE);
            if (alarm_deadline != NULL) *alarm_deadline = 0U;
        }
        if ((bits & CBB_EVT_RECORDING) != 0U) {
            logger_command = CBB_LOG_CTRL_STOP;
            if (xQueueSend(g_cbb_logger_control_queue, &logger_command,
                           pdMS_TO_TICKS(100U)) == pdPASS) {
                xEventGroupClearBits(g_cbb_event_group, CBB_EVT_RECORDING);
                xEventGroupSetBits(g_cbb_event_group, CBB_EVT_STOPPING);
                set_state(CBB_STATE_STOPPING);
            }
        } else if (state == CBB_STATE_ALARM) {
            xEventGroupClearBits(g_cbb_event_group, CBB_EVT_ALARM_ACTIVE);
            CBB_Port_SetAlarm(false);
            set_state(CBB_STATE_IDLE);
        }
        break;

    case CBB_CMD_NEXT_SCREEN:
        snapshot_lock();
        s_snapshot.screen_index = (uint8_t)((s_snapshot.screen_index + 1U) % 2U);
        snapshot_unlock();
        break;

    case CBB_CMD_MARK_EVENT:
        post_manual_mark();
        break;

    case CBB_CMD_CLEAR_FAULT:
        if (state == CBB_STATE_FAULT) {
            bits = xEventGroupGetBits(g_cbb_event_group);
            if ((bits & CBB_EVT_SENSOR_FAULT) != 0U) break;
            snapshot_lock();
            s_snapshot.serial_ok = true;
            snapshot_unlock();
            xEventGroupClearBits(g_cbb_event_group,
                                 CBB_EVT_LOGGER_FAULT | CBB_EVT_ALARM_ACTIVE);
            CBB_Port_SetAlarm(false);
            set_state(CBB_STATE_IDLE);
        }
        break;

    default:
        break;
    }
}

static void handle_message(const CBB_SystemMessage *message,
                           TickType_t *alarm_deadline)
{
    switch (message->type) {
    case CBB_MSG_EVENT_DETECTED:
    {
        CBB_SystemState current_state;
        snapshot_lock();
        current_state = s_snapshot.state;
        snapshot_unlock();
        if ((current_state != CBB_STATE_IDLE) &&
            (current_state != CBB_STATE_RECORDING) &&
            (current_state != CBB_STATE_ALARM)) {
            break;
        }
        snapshot_lock();
        s_snapshot.latest_event = message->event.type;
        snapshot_unlock();
        CBB_Port_SetAlarm(true);
        xEventGroupSetBits(g_cbb_event_group, CBB_EVT_ALARM_ACTIVE);
        *alarm_deadline = xTaskGetTickCount() + pdMS_TO_TICKS(CBB_ALARM_HOLD_MS);
        set_state(CBB_STATE_ALARM);
        break;
    }

    case CBB_MSG_SENSOR_FAULT:
    {
        CBB_LoggerControl logger_command = CBB_LOG_CTRL_STOP;
        snapshot_lock();
        s_snapshot.sensor_ok = false;
        snapshot_unlock();
        xEventGroupSetBits(g_cbb_event_group, CBB_EVT_SENSOR_FAULT);
        if ((xEventGroupGetBits(g_cbb_event_group) & CBB_EVT_RECORDING) != 0U) {
            xEventGroupClearBits(g_cbb_event_group, CBB_EVT_RECORDING);
            (void)xQueueSend(g_cbb_logger_control_queue, &logger_command,
                             pdMS_TO_TICKS(20U));
        }
        set_state(CBB_STATE_FAULT);
        break;
    }

    case CBB_MSG_SENSOR_RECOVERED:
        snapshot_lock();
        s_snapshot.sensor_ok = true;
        snapshot_unlock();
        xEventGroupClearBits(g_cbb_event_group, CBB_EVT_SENSOR_FAULT);
        break;

    case CBB_MSG_LOGGER_STARTED:
        snapshot_lock();
        s_snapshot.serial_ok = true;
        snapshot_unlock();
        xEventGroupSetBits(g_cbb_event_group, CBB_EVT_RECORDING);
        xEventGroupClearBits(g_cbb_event_group, CBB_EVT_LOGGER_FAULT);
        set_state(CBB_STATE_RECORDING);
        break;

    case CBB_MSG_LOGGER_STOPPED:
        xEventGroupClearBits(g_cbb_event_group,
                             CBB_EVT_RECORDING | CBB_EVT_STOPPING);
        if ((xEventGroupGetBits(g_cbb_event_group) &
             (CBB_EVT_SENSOR_FAULT | CBB_EVT_LOGGER_FAULT)) != 0U)
            set_state(CBB_STATE_FAULT);
        else
            set_state(CBB_STATE_IDLE);
        break;

    case CBB_MSG_LOGGER_FAULT:
        snapshot_lock();
        s_snapshot.serial_ok = false;
        snapshot_unlock();
        xEventGroupSetBits(g_cbb_event_group, CBB_EVT_LOGGER_FAULT);
        xEventGroupClearBits(g_cbb_event_group,
                             CBB_EVT_RECORDING | CBB_EVT_STOPPING);
        set_state(CBB_STATE_FAULT);
        CBB_Port_SetAlarm(true);
        break;

    default:
        break;
    }
}

void CBB_SystemManager_Task(void *argument)
{
    CBB_CommandType command;
    CBB_SystemMessage message;
    TickType_t alarm_deadline = 0U;
    TickType_t health_wake;
    (void)argument;

    memset(&s_snapshot, 0, sizeof(s_snapshot));
    s_snapshot.state = CBB_STATE_INIT;
    s_snapshot.sensor_ok = true;
    s_snapshot.serial_ok = true;
    CBB_Port_SetAlarm(false);
    set_state(CBB_STATE_IDLE);
    CBB_Health_StartWatchdog();
    health_wake = xTaskGetTickCount();

    for (;;) {
        while (xQueueReceive(g_cbb_command_queue, &command, 0U) == pdPASS) {
            handle_command(command, &alarm_deadline);
        }
        while (xQueueReceive(g_cbb_message_queue, &message, 0U) == pdPASS) {
            handle_message(&message, &alarm_deadline);
        }

        if ((alarm_deadline != 0U) &&
            ((int32_t)(xTaskGetTickCount() - alarm_deadline) >= 0)) {
            CBB_SystemState state;
            CBB_Port_SetAlarm(false);
            xEventGroupClearBits(g_cbb_event_group, CBB_EVT_ALARM_ACTIVE);
            alarm_deadline = 0U;
            snapshot_lock();
            state = s_snapshot.state;
            snapshot_unlock();
            if (state == CBB_STATE_ALARM) {
                EventBits_t bits = xEventGroupGetBits(g_cbb_event_group);
                if ((bits & CBB_EVT_RECORDING) != 0U)
                    set_state(CBB_STATE_RECORDING);
                else
                    set_state(CBB_STATE_IDLE);
            }
        }

        if ((xTaskGetTickCount() - health_wake) >=
            pdMS_TO_TICKS(CBB_HEALTH_CHECK_MS)) {
            (void)CBB_Health_CheckAndRefresh();
            health_wake = xTaskGetTickCount();
        }

        vTaskDelay(pdMS_TO_TICKS(CBB_MANAGER_PERIOD_MS));
    }
}
