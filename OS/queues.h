#ifndef CBB_QUEUES_H
#define CBB_QUEUES_H

#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "../Application/app_types.h"

#define CBB_LOG_QUEUE_LENGTH       32U
#define CBB_COMMAND_QUEUE_LENGTH    8U
#define CBB_MESSAGE_QUEUE_LENGTH   12U
#define CBB_LOG_CTRL_QUEUE_LENGTH   4U

extern QueueHandle_t g_cbb_log_queue;
extern QueueHandle_t g_cbb_command_queue;
extern QueueHandle_t g_cbb_message_queue;
extern QueueHandle_t g_cbb_logger_control_queue;
extern SemaphoreHandle_t g_cbb_state_mutex;
extern SemaphoreHandle_t g_cbb_i2c_mutex;
extern SemaphoreHandle_t g_cbb_uart_mutex;

BaseType_t CBB_Queues_Init(void);
BaseType_t CBB_Queues_SendCommand(CBB_CommandType command, TickType_t wait);
BaseType_t CBB_Queues_SendMessage(const CBB_SystemMessage *message,
                                 TickType_t wait);
BaseType_t CBB_Queues_SendLog(const CBB_LogRecord *record, TickType_t wait);

#endif
