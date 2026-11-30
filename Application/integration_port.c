#include "integration_port.h"
#include "system_manager.h"

#include <math.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "../Core/board_config.h"
#include "../Drivers/Bus/i2c_reg.h"
#include "../Drivers/MPU6050/mpu6050.h"
#include "../Drivers/Output/alarm.h"
#include "../Drivers/RTC/ds3231.h"
#include "../Services/EventDetection/event_detection.h"
#include "../Services/HMI/hmi.h"
#include "../Services/Logger/logger.h"
#include "../Services/Speed/speed.h"
#include "../Services/Telemetry/telemetry.h"
#include "../OS/queues.h"

static bool s_sensor_initialized;
static bool s_rtc_initialized;
static uint32_t s_last_rtc_retry_ms;
static volatile CBB_EventType s_pending_telemetry_event;

bool CBB_Port_Init(void)
{
    bool hmi_ok;
    CBB_I2C_Init();
    CBB_Alarm_Init();
    CBB_Speed_Init();
    CBB_EventDetection_Reset();
    CBB_Telemetry_Init();
    s_sensor_initialized = CBB_MPU6050_Init();
    s_rtc_initialized = CBB_DS3231_Init();
    hmi_ok = CBB_HMI_Init();

    /* Let the RTOS and HMI start even when the sensor is absent at boot.
     * SensorTask will report FAULT and retry initialization periodically. */
    return hmi_ok;
}

bool CBB_Port_ReadSensorSample(CBB_SensorSample *sample)
{
    CBB_ImuData imu;
    bool ok;
    bool was_uninit;
    const float rad_to_deg = 57.2957795f;
    if (sample == NULL) return false;
    memset(&sample->datetime, 0, sizeof(sample->datetime));
    sample->timestamp_ms = CBB_Port_GetTimestampMs();
    if (xSemaphoreTake(g_cbb_i2c_mutex, pdMS_TO_TICKS(20U)) != pdPASS)
        return false;
    was_uninit = !s_sensor_initialized;
    if (!s_sensor_initialized) {
        s_sensor_initialized = CBB_MPU6050_Init();
        if (was_uninit && s_sensor_initialized) {
            CBB_EventDetection_Reset();
        }
    }
    ok = s_sensor_initialized && CBB_MPU6050_ReadImu(&imu);
    if (!ok) s_sensor_initialized = false;
    if (!s_rtc_initialized &&
        ((uint32_t)(sample->timestamp_ms - s_last_rtc_retry_ms) >=
         CBB_RTC_RETRY_MS)) {
        s_last_rtc_retry_ms = sample->timestamp_ms;
        s_rtc_initialized = CBB_DS3231_Init();
    }
    if (s_rtc_initialized && !CBB_DS3231_Read(&sample->datetime))
        s_rtc_initialized = false;
    (void)xSemaphoreGive(g_cbb_i2c_mutex);
    if (!ok) return false;
    sample->accel_x_g = imu.accel_x_g;
    sample->accel_y_g = imu.accel_y_g;
    sample->accel_z_g = imu.accel_z_g;
    sample->accel_magnitude_g = sqrtf((imu.accel_x_g * imu.accel_x_g) +
                                      (imu.accel_y_g * imu.accel_y_g) +
                                      (imu.accel_z_g * imu.accel_z_g));
    sample->gyro_x_dps = imu.gyro_x_dps;
    sample->gyro_y_dps = imu.gyro_y_dps;
    sample->gyro_z_dps = imu.gyro_z_dps;
    sample->gyro_magnitude_dps = sqrtf((imu.gyro_x_dps * imu.gyro_x_dps) +
                                       (imu.gyro_y_dps * imu.gyro_y_dps) +
                                       (imu.gyro_z_dps * imu.gyro_z_dps));
    /* Chi tinh goc nghieng khi gia toc gan 1g de tranh bao lat gia */
    if ((sample->accel_magnitude_g >= 0.65f) &&
        (sample->accel_magnitude_g <= 1.35f)) {
        sample->pitch_deg = atan2f(-imu.accel_x_g,
                                   sqrtf((imu.accel_y_g * imu.accel_y_g) +
                                         (imu.accel_z_g * imu.accel_z_g))) * rad_to_deg;
        sample->roll_deg = atan2f(imu.accel_y_g, imu.accel_z_g) * rad_to_deg;
    } else {
        sample->pitch_deg = 0.0f;
        sample->roll_deg = 0.0f;
    }
    sample->speed_kmh = CBB_Speed_GetKmh(sample->timestamp_ms);
    return true;
}

bool CBB_Port_DetectEvent(const CBB_SensorSample *sample,
                          CBB_DetectedEvent *event)
{
    return CBB_EventDetection_Evaluate(sample, event);
}

CBB_CommandType CBB_Port_ReadButtonCommand(void)
{
    CBB_SystemSnapshot snapshot;
    CBB_SystemState state = CBB_STATE_INIT;
    if (CBB_SystemManager_GetSnapshot(&snapshot)) state = snapshot.state;
    return CBB_HMI_ReadCommand(CBB_Port_GetTimestampMs(), state);
}

void CBB_Port_RenderDisplay(const CBB_SystemSnapshot *snapshot)
{
    (void)CBB_HMI_Render(snapshot);
}

void CBB_Port_SetAlarm(bool enabled)
{
    CBB_Alarm_Set(enabled);
}

bool CBB_Port_LoggerOpen(uint32_t start_timestamp_ms)
{
    taskENTER_CRITICAL();
    s_pending_telemetry_event = CBB_EVENT_NONE;
    taskEXIT_CRITICAL();
    return CBB_Logger_Open(start_timestamp_ms);
}

bool CBB_Port_LoggerWrite(const CBB_LogRecord *record)
{
    return CBB_Logger_Write(record);
}

bool CBB_Port_LoggerFlush(void)
{
    return CBB_Logger_Flush();
}

bool CBB_Port_LoggerClose(void)
{
    return CBB_Logger_Close();
}

uint32_t CBB_Port_GetTimestampMs(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

void CBB_Port_StreamTelemetry(const CBB_SensorSample *sample,
                              CBB_EventType event)
{
    taskENTER_CRITICAL();
    if ((event == CBB_EVENT_NONE) &&
        (s_pending_telemetry_event != CBB_EVENT_NONE)) {
        event = s_pending_telemetry_event;
        s_pending_telemetry_event = CBB_EVENT_NONE;
    }
    taskEXIT_CRITICAL();
    CBB_Telemetry_Publish(sample, event);
}

void CBB_Port_QueueTelemetryEvent(CBB_EventType event)
{
    taskENTER_CRITICAL();
    s_pending_telemetry_event = event;
    taskEXIT_CRITICAL();
}

void CBB_Port_ProcessTelemetryCommands(void)
{
    CBB_DateTime datetime;
    if (!CBB_Telemetry_PollTimeCommand(&datetime)) return;
    if (xSemaphoreTake(g_cbb_i2c_mutex, pdMS_TO_TICKS(20U)) != pdPASS)
        return;
    s_rtc_initialized = CBB_DS3231_Set(&datetime);
    (void)xSemaphoreGive(g_cbb_i2c_mutex);
}
