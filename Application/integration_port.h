#ifndef CBB_INTEGRATION_PORT_H
#define CBB_INTEGRATION_PORT_H

#include "app_types.h"

bool CBB_Port_Init(void);

/*
 * N1 implements the sensor and detection adapters below.
 * Return false when a sample cannot be obtained.
 */
bool CBB_Port_ReadSensorSample(CBB_SensorSample *sample);
bool CBB_Port_DetectEvent(const CBB_SensorSample *sample,
                          CBB_DetectedEvent *event);

/* N2 implements buttons, ST7735, alarm output and PC Serial CSV logger. */
CBB_CommandType CBB_Port_ReadButtonCommand(void);
void CBB_Port_RenderDisplay(const CBB_SystemSnapshot *snapshot);
void CBB_Port_SetAlarm(bool enabled);

bool CBB_Port_LoggerOpen(uint32_t start_timestamp_ms);
bool CBB_Port_LoggerWrite(const CBB_LogRecord *record);
bool CBB_Port_LoggerFlush(void);
bool CBB_Port_LoggerClose(void);

/* Monotonic or RTC-derived timestamp used in CSV records. */
uint32_t CBB_Port_GetTimestampMs(void);
void CBB_Port_StreamTelemetry(const CBB_SensorSample *sample,
                              CBB_EventType event);
void CBB_Port_QueueTelemetryEvent(CBB_EventType event);
void CBB_Port_ProcessTelemetryCommands(void);

#endif
