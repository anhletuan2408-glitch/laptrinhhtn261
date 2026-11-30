#include "telemetry.h"

#include <stdio.h>
#include <string.h>
#include "FreeRTOS.h"
#include "semphr.h"
#include "../../Drivers/Telemetry/uart_reg.h"
#include "../../OS/queues.h"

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

static uint32_t days_in_month(uint32_t year, uint32_t month)
{
    static const uint8_t days[12] = {
        31U, 28U, 31U, 30U, 31U, 30U, 31U, 31U, 30U, 31U, 30U, 31U
    };
    if ((month == 2U) &&
        (((year % 4U) == 0U) && (((year % 100U) != 0U) || ((year % 400U) == 0U)))) {
        return 29U;
    }
    return days[month - 1U];
}

/* Phan tich chat che TIME,YYYY,MM,DD,HH,MM,SS (chi nhan chu so, dung mien) */
static bool parse_time_command(const char *cmd, CBB_DateTime *datetime)
{
    uint32_t fields[6];
    const char *p = cmd + 5U;
    size_t i;

    if ((datetime == NULL) || (strncmp(cmd, "TIME,", 5U) != 0)) return false;

    for (i = 0U; i < 6U; ++i) {
        uint32_t value = 0U;
        uint8_t digits = 0U;
        while ((*p >= '0') && (*p <= '9')) {
            if (++digits > 4U) return false;
            value = (value * 10U) + (uint32_t)(*p - '0');
            p++;
        }
        if (digits == 0U) return false;
        if (i < 5U) {
            if (*p != ',') return false;
            p++;
        } else if (*p != '\0') {
            return false;
        }
        fields[i] = value;
    }

    if ((fields[0] < 2000U) || (fields[0] > 2099U) ||
        (fields[1] < 1U) || (fields[1] > 12U) ||
        (fields[2] < 1U) || (fields[2] > days_in_month(fields[0], fields[1])) ||
        (fields[3] > 23U) || (fields[4] > 59U) || (fields[5] > 59U)) {
        return false;
    }

    datetime->year = (uint16_t)fields[0];
    datetime->month = (uint8_t)fields[1];
    datetime->day = (uint8_t)fields[2];
    datetime->hour = (uint8_t)fields[3];
    datetime->minute = (uint8_t)fields[4];
    datetime->second = (uint8_t)fields[5];
    datetime->valid = true;
    return true;
}

void CBB_Telemetry_Init(void)
{
    CBB_UART_Init();
}

void CBB_Telemetry_Publish(const CBB_SensorSample *sample,
                           CBB_EventType event)
{
    char line[128];
    char datetime[20];
    char spd[12], ax[12], ay[12], az[12], am[12];
    int length;
    if (sample == NULL) return;
    format_datetime(&sample->datetime, datetime);
    format_fixed(sample->speed_kmh, 2U, spd, sizeof(spd));
    format_fixed(sample->accel_x_g, 3U, ax, sizeof(ax));
    format_fixed(sample->accel_y_g, 3U, ay, sizeof(ay));
    format_fixed(sample->accel_z_g, 3U, az, sizeof(az));
    format_fixed(sample->accel_magnitude_g, 3U, am, sizeof(am));

    length = snprintf(line, sizeof(line),
        "CBB,%lu,%s,%s,%s,%s,%s,%s,%s\n",
        (unsigned long)sample->timestamp_ms, datetime, spd, ax, ay, az, am,
        event_name(event));
    if ((length <= 0) || ((size_t)length >= sizeof(line))) return;

    if (g_cbb_uart_mutex != NULL) {
        if (xSemaphoreTake(g_cbb_uart_mutex, pdMS_TO_TICKS(50U)) != pdPASS)
            return;
    }
    (void)CBB_UART_Write(line, (size_t)length);
    if (g_cbb_uart_mutex != NULL) {
        (void)xSemaphoreGive(g_cbb_uart_mutex);
    }
}

bool CBB_Telemetry_PollTimeCommand(CBB_DateTime *datetime)
{
    static char command[64];
    static size_t used;
    static bool discard;
    uint8_t byte;

    while (CBB_UART_ReadByte(&byte)) {
        if ((byte == '\n') || (byte == '\r')) {
            if (discard) {
                discard = false;
                used = 0U;
                continue;
            }
            if (used == 0U) continue;
            command[used] = '\0';
            used = 0U;
            if (parse_time_command(command, datetime)) return true;
        } else if (discard) {
            continue;
        } else if (used < (sizeof(command) - 1U)) {
            command[used++] = (char)byte;
        } else {
            /* Bo qua toan bo dong vuot 63 ky tu cho toi khi gap xuong dong */
            discard = true;
            used = 0U;
        }
    }
    return false;
}
