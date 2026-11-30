#include "queues.h"

QueueHandle_t g_cbb_log_queue = NULL;
QueueHandle_t g_cbb_command_queue = NULL;
QueueHandle_t g_cbb_message_queue = NULL;
QueueHandle_t g_cbb_logger_control_queue = NULL;
SemaphoreHandle_t g_cbb_state_mutex = NULL;
SemaphoreHandle_t g_cbb_i2c_mutex = NULL;
SemaphoreHandle_t g_cbb_uart_mutex = NULL;

BaseType_t CBB_Queues_Init(void)
{
    g_cbb_log_queue = xQueueCreate(CBB_LOG_QUEUE_LENGTH,
                                   sizeof(CBB_LogRecord));
    g_cbb_command_queue = xQueueCreate(CBB_COMMAND_QUEUE_LENGTH,
                                       sizeof(CBB_CommandType));
    g_cbb_message_queue = xQueueCreate(CBB_MESSAGE_QUEUE_LENGTH,
                                       sizeof(CBB_SystemMessage));
    g_cbb_logger_control_queue = xQueueCreate(CBB_LOG_CTRL_QUEUE_LENGTH,
                                              sizeof(CBB_LoggerControl));
    g_cbb_state_mutex = xSemaphoreCreateMutex();
    g_cbb_i2c_mutex = xSemaphoreCreateMutex();
    g_cbb_uart_mutex = xSemaphoreCreateMutex();

    if ((g_cbb_log_queue == NULL) || (g_cbb_command_queue == NULL) ||
        (g_cbb_message_queue == NULL) ||
        (g_cbb_logger_control_queue == NULL) ||
        (g_cbb_state_mutex == NULL) || (g_cbb_i2c_mutex == NULL) ||
        (g_cbb_uart_mutex == NULL)) {
        return pdFAIL;
    }
    return pdPASS;
}

BaseType_t CBB_Queues_SendCommand(CBB_CommandType command, TickType_t wait)
{
    return xQueueSend(g_cbb_command_queue, &command, wait);
}

BaseType_t CBB_Queues_SendMessage(const CBB_SystemMessage *message,
                                 TickType_t wait)
{
    return xQueueSend(g_cbb_message_queue, message, wait);
}

BaseType_t CBB_Queues_SendLog(const CBB_LogRecord *record, TickType_t wait)
{
    return xQueueSend(g_cbb_log_queue, record, wait);
}
