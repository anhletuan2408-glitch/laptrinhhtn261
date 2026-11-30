#include "logger.h"

#include <stdio.h>
#include <string.h>
#include "../../Drivers/Telemetry/uart_reg.h"

static bool s_open;
static uint32_t s_session_id;
static uint32_t s_record_count;

static void format_datetime(const CBB_DateTime *dt, char output[20])
{
    if ((dt != NULL) && dt->valid) {
        (void)snprintf(output, 20U, "%04u-%02u-%02u %02u:%02u:%02u",
            (unsigned)dt->year, (unsigned)dt->month, (unsigned)dt->day,
            (unsigned)dt->hour, (unsigned)dt->minute, (unsigned)dt->second);
    } else {
        (void)strcpy(output, "RTC_INVALID");
    }
}

static const char *event_name(CBB_EventType event)
{
    switch (event) {
    case CBB_EVENT_HARD_BRAKE: return "HARD_BRAKE";
    case CBB_EVENT_CRASH: return "CRASH";
    case CBB_EVENT_MANUAL_MARK: return "MANUAL_MARK";
    case CBB_EVENT_OVERSPEED: return "OVERSPEED";
    default: return "NONE";
    }
}

bool CBB_Logger_Open(uint32_t start_timestamp_ms)
{
    char banner[160];
    int length;
    static const char csv_header[] =
        "#CSV_HEADER,timestamp_ms,datetime,speed_kmh,accel_x_g,accel_y_g,accel_z_g,accel_mag_g,event\r\n";

    if (s_open) return true;
    s_session_id++;
    s_record_count = 0U;

    length = snprintf(banner, sizeof(banner),
                      "CBB_SESSION,START,%lu,%lu\r\n",
                      (unsigned long)s_session_id,
                      (unsigned long)start_timestamp_ms);
    if ((length <= 0) || ((size_t)length >= sizeof(banner))) return false;
    if (!CBB_UART_Write(banner, (size_t)length)) return false;
    if (!CBB_UART_Write(csv_header, strlen(csv_header))) return false;

    s_open = true;
    return true;
}

bool CBB_Logger_Write(const CBB_LogRecord *record)
{
    char line[160];
    char datetime[20];
    int length;
    const CBB_SensorSample *s;

    if (!s_open || (record == NULL)) return false;
    s = &record->sample;
    format_datetime(&s->datetime, datetime);
    length = snprintf(line, sizeof(line),
        "CBB,%lu,%s,%.2f,%.3f,%.3f,%.3f,%.3f,%s\r\n",
        (unsigned long)s->timestamp_ms, datetime, (double)s->speed_kmh,
        (double)s->accel_x_g, (double)s->accel_y_g, (double)s->accel_z_g,
        (double)s->accel_magnitude_g,
        event_name(record->kind == CBB_LOG_RECORD_EVENT ? record->event :
                                                        CBB_EVENT_NONE));
    if ((length <= 0) || ((size_t)length >= sizeof(line))) return false;
    if (!CBB_UART_Write(line, (size_t)length)) return false;
    s_record_count++;
    return true;
}

bool CBB_Logger_Flush(void)
{
    /* USART2 writes synchronously to hardware TX shift register. */
    return true;
}

bool CBB_Logger_Close(void)
{
    char footer[64];
    int length;
    bool ok = true;

    if (!s_open) return true;
    length = snprintf(footer, sizeof(footer),
                      "CBB_SESSION,STOP,%lu,%lu\r\n",
                      (unsigned long)s_session_id,
                      (unsigned long)s_record_count);
    if ((length > 0) && ((size_t)length < sizeof(footer))) {
        ok = CBB_UART_Write(footer, (size_t)length);
    }
    s_open = false;
    return ok;
}
