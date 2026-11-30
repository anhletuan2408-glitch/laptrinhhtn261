#include "logger.h"

#include <stdio.h>
#include <string.h>
#include "FreeRTOS.h"
#include "semphr.h"
#include "../../Drivers/Telemetry/uart_reg.h"
#include "../../OS/queues.h"

static bool s_open;
static uint32_t s_session_id;
static uint32_t s_record_count;

/* Dinh dang so thuc dang co dinh (2 hoac 3 chu so thap phan) khong dung %f */
static void format_fixed(float value, uint8_t decimals, char *out, size_t size)
{
    float scale = (decimals == 2U) ? 100.0f : 1000.0f;
    int32_t divisor = (decimals == 2U) ? 100 : 1000;
    bool neg = false;
    int32_t scaled;

    if (!(value == value)) value = 0.0f;
    if (value < 0.0f) {
        neg = true;
        value = -value;
    }
    if (value > 9999.0f) value = 9999.0f;
    scaled = (int32_t)(value * scale + 0.5f);
    if (scaled == 0) neg = false;

    if (decimals == 2U) {
        (void)snprintf(out, size, "%s%ld.%02ld",
                       neg ? "-" : "",
                       (long)(scaled / divisor), (long)(scaled % divisor));
    } else {
        (void)snprintf(out, size, "%s%ld.%03ld",
                       neg ? "-" : "",
                       (long)(scaled / divisor), (long)(scaled % divisor));
    }
}

static bool uart_write_locked(const char *data, size_t length)
{
    bool ok;
    if (g_cbb_uart_mutex != NULL) {
        if (xSemaphoreTake(g_cbb_uart_mutex, pdMS_TO_TICKS(50U)) != pdPASS)
            return false;
    }
    ok = CBB_UART_Write(data, length);
    if (g_cbb_uart_mutex != NULL) {
        (void)xSemaphoreGive(g_cbb_uart_mutex);
    }
    return ok;
}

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
    uint32_t next_id;
    bool ok;
    static const char csv_header[] =
        "#CSV_HEADER,timestamp_ms,datetime,speed_kmh,accel_x_g,accel_y_g,accel_z_g,accel_mag_g,event\r\n";

    if (s_open) return true;
    next_id = s_session_id + 1U;

    length = snprintf(banner, sizeof(banner),
                      "CBB_SESSION,START,%lu,%lu\r\n",
                      (unsigned long)next_id,
                      (unsigned long)start_timestamp_ms);
    if ((length <= 0) || ((size_t)length >= sizeof(banner))) return false;

    /* Giu mutex xuyen suot banner + header de tranh xen dong telemetry */
    if (g_cbb_uart_mutex != NULL) {
        if (xSemaphoreTake(g_cbb_uart_mutex, pdMS_TO_TICKS(50U)) != pdPASS)
            return false;
    }
    ok = CBB_UART_Write(banner, (size_t)length) &&
         CBB_UART_Write(csv_header, strlen(csv_header));
    if (g_cbb_uart_mutex != NULL) {
        (void)xSemaphoreGive(g_cbb_uart_mutex);
    }
    if (!ok) return false;

    s_session_id = next_id;
    s_record_count = 0U;
    s_open = true;
    return true;
}

bool CBB_Logger_Write(const CBB_LogRecord *record)
{
    char line[160];
    char datetime[20];
    char spd[12], ax[12], ay[12], az[12], am[12];
    int length;
    const CBB_SensorSample *s;

    if (!s_open || (record == NULL)) return false;
    s = &record->sample;
    format_datetime(&s->datetime, datetime);
    format_fixed(s->speed_kmh, 2U, spd, sizeof(spd));
    format_fixed(s->accel_x_g, 3U, ax, sizeof(ax));
    format_fixed(s->accel_y_g, 3U, ay, sizeof(ay));
    format_fixed(s->accel_z_g, 3U, az, sizeof(az));
    format_fixed(s->accel_magnitude_g, 3U, am, sizeof(am));

    length = snprintf(line, sizeof(line),
        "CBB,%lu,%s,%s,%s,%s,%s,%s,%s\r\n",
        (unsigned long)s->timestamp_ms, datetime, spd, ax, ay, az, am,
        event_name(record->kind == CBB_LOG_RECORD_EVENT ? record->event :
                                                        CBB_EVENT_NONE));
    if ((length <= 0) || ((size_t)length >= sizeof(line))) return false;
    if (!uart_write_locked(line, (size_t)length)) return false;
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
        ok = uart_write_locked(footer, (size_t)length);
    }
    s_open = false;
    return ok;
}
