#include "telemetry.h"

#include <stdio.h>
#include <string.h>
#include "../../Drivers/Telemetry/uart_reg.h"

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

void CBB_Telemetry_Init(void)
{
    CBB_UART_Init();
}

void CBB_Telemetry_Publish(const CBB_SensorSample *sample,
                           CBB_EventType event)
{
    char line[128];
    char datetime[20];
    int length;
    if (sample == NULL) return;
    format_datetime(&sample->datetime, datetime);
    length = snprintf(line, sizeof(line),
        "CBB,%lu,%s,%.2f,%.3f,%.3f,%.3f,%.3f,%s\n",
        (unsigned long)sample->timestamp_ms, datetime, (double)sample->speed_kmh,
        (double)sample->accel_x_g, (double)sample->accel_y_g,
        (double)sample->accel_z_g, (double)sample->accel_magnitude_g,
        event_name(event));
    if ((length > 0) && ((size_t)length < sizeof(line)))
        (void)CBB_UART_Write(line, (size_t)length);
}

bool CBB_Telemetry_PollTimeCommand(CBB_DateTime *datetime)
{
    static char command[64];
    static size_t used;
    uint8_t byte;
    unsigned year, month, day, hour, minute, second;
    while (CBB_UART_ReadByte(&byte)) {
        if ((byte == '\n') || (byte == '\r')) {
            if (used == 0U) continue;
            command[used] = '\0';
            used = 0U;
            if ((datetime != NULL) &&
                (sscanf(command, "TIME,%u,%u,%u,%u,%u,%u",
                        &year, &month, &day, &hour, &minute, &second) == 6)) {
                datetime->year = (uint16_t)year;
                datetime->month = (uint8_t)month;
                datetime->day = (uint8_t)day;
                datetime->hour = (uint8_t)hour;
                datetime->minute = (uint8_t)minute;
                datetime->second = (uint8_t)second;
                datetime->valid = true;
                return true;
            }
        } else if (used < (sizeof(command) - 1U)) {
            command[used++] = (char)byte;
        } else {
            used = 0U;
        }
    }
    return false;
}
