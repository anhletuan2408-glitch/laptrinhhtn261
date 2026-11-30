#ifndef CBB_APP_TYPES_H
#define CBB_APP_TYPES_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    CBB_STATE_INIT = 0,
    CBB_STATE_IDLE,
    CBB_STATE_STARTING,
    CBB_STATE_RECORDING,
    CBB_STATE_ALARM,
    CBB_STATE_STOPPING,
    CBB_STATE_FAULT
} CBB_SystemState;

typedef enum {
    CBB_EVENT_NONE = 0,
    CBB_EVENT_HARD_BRAKE,
    CBB_EVENT_CRASH,
    CBB_EVENT_MANUAL_MARK,
    CBB_EVENT_OVERSPEED
} CBB_EventType;

typedef enum {
    CBB_CMD_NONE = 0,
    CBB_CMD_START_RECORDING,
    CBB_CMD_STOP_RECORDING,
    CBB_CMD_NEXT_SCREEN,
    CBB_CMD_MARK_EVENT,
    CBB_CMD_CLEAR_FAULT,
    CBB_CMD_SILENCE_ALARM
} CBB_CommandType;

typedef struct {
    uint16_t year;
    uint8_t month;
    uint8_t day;
    uint8_t hour;
    uint8_t minute;
    uint8_t second;
    bool valid;
} CBB_DateTime;

typedef struct {
    uint32_t timestamp_ms;
    CBB_DateTime datetime;
    float accel_x_g;
    float accel_y_g;
    float accel_z_g;
    float accel_magnitude_g;
    float gyro_x_dps;
    float gyro_y_dps;
    float gyro_z_dps;
    float gyro_magnitude_dps;
    float pitch_deg;
    float roll_deg;
    float speed_kmh;
} CBB_SensorSample;

typedef struct {
    CBB_EventType type;
    uint32_t timestamp_ms;
    CBB_SensorSample sample;
} CBB_DetectedEvent;

typedef enum {
    CBB_LOG_RECORD_SAMPLE = 0,
    CBB_LOG_RECORD_EVENT
} CBB_LogRecordType;

typedef struct {
    CBB_LogRecordType kind;
    CBB_SensorSample sample;
    CBB_EventType event;
} CBB_LogRecord;

typedef enum {
    CBB_LOG_CTRL_START = 0,
    CBB_LOG_CTRL_STOP,
    CBB_LOG_CTRL_FLUSH
} CBB_LoggerControl;

typedef enum {
    CBB_MSG_EVENT_DETECTED = 0,
    CBB_MSG_SENSOR_FAULT,
    CBB_MSG_SENSOR_RECOVERED,
    CBB_MSG_LOGGER_STARTED,
    CBB_MSG_LOGGER_STOPPED,
    CBB_MSG_LOGGER_FAULT
} CBB_SystemMessageType;

typedef struct {
    CBB_SystemMessageType type;
    CBB_DetectedEvent event;
} CBB_SystemMessage;

typedef struct {
    CBB_SystemState state;
    CBB_SensorSample latest_sample;
    CBB_EventType latest_event;
    bool recording;
    bool sensor_ok;
    bool serial_ok;
    uint8_t screen_index;
    uint32_t dropped_log_records;
} CBB_SystemSnapshot;

#endif
