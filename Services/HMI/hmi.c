#include "hmi.h"

#include <stdio.h>
#include "../../Drivers/Button/button.h"
#include "../../Drivers/Display/st7735.h"

static const char *state_text(CBB_SystemState state)
{
    switch (state) {
    case CBB_STATE_IDLE: return "IDLE";
    case CBB_STATE_STARTING: return "STARTING";
    case CBB_STATE_RECORDING: return "RECORDING";
    case CBB_STATE_ALARM: return "ALARM";
    case CBB_STATE_STOPPING: return "STOPPING";
    case CBB_STATE_FAULT: return "FAULT";
    default: return "INIT";
    }
}

static void format_time(const CBB_DateTime *datetime, char output[9])
{
    if ((datetime != NULL) && datetime->valid) {
        (void)snprintf(output, 9U, "%02u:%02u:%02u",
            (unsigned)datetime->hour, (unsigned)datetime->minute,
            (unsigned)datetime->second);
    } else {
        (void)snprintf(output, 9U, "--:--:--");
    }
}

/* Dinh dang toc do XXX.X bang so nguyen de khong dung _printf_float */
static void format_speed(float kmh, char output[12])
{
    int32_t tenths;
    if (!(kmh > 0.0f)) {
        kmh = 0.0f;
    } else if (kmh > 999.9f) {
        kmh = 999.9f;
    }
    tenths = (int32_t)(kmh * 10.0f + 0.5f);
    (void)snprintf(output, 12U, "%3ld.%ld",
                   (long)(tenths / 10), (long)(tenths % 10));
}

bool CBB_HMI_Init(void)
{
    CBB_Button_Init();
    return CBB_ST7735_Init();
}

CBB_CommandType CBB_HMI_ReadCommand(uint32_t now_ms, CBB_SystemState state)
{
    return CBB_Button_Poll(now_ms, state);
}

bool CBB_HMI_Render(const CBB_SystemSnapshot *snapshot)
{
    char speed[12];
    char time[9];
    char state_buf[12];
    static bool s_layout_ready = false;
    static CBB_SystemState s_last_state = CBB_STATE_INIT;
    static uint8_t s_last_screen = 0xFFU;
    static CBB_EventType s_last_event = CBB_EVENT_NONE;
    static bool alert_visible = true;
    bool full_redraw;
    bool is_alert;

    if (snapshot == NULL) return false;
    format_speed(snapshot->latest_sample.speed_kmh, speed);
    format_time(&snapshot->latest_sample.datetime, time);

    is_alert = (snapshot->state == CBB_STATE_ALARM) ||
               (snapshot->state == CBB_STATE_FAULT);
    full_redraw = !s_layout_ready ||
                  (snapshot->state != s_last_state) ||
                  (!is_alert && (snapshot->screen_index != s_last_screen)) ||
                  ((snapshot->state == CBB_STATE_ALARM) &&
                   (snapshot->latest_event != s_last_event));
    s_layout_ready = true;
    s_last_state = snapshot->state;
    s_last_screen = snapshot->screen_index;
    s_last_event = snapshot->latest_event;

    if (snapshot->state == CBB_STATE_FAULT) {
        if (full_redraw) {
            CBB_ST7735_Fill(CBB_COLOR_RED);
            CBB_ST7735_DrawText(8U, 12U, "WARNING", CBB_COLOR_YELLOW,
                               CBB_COLOR_RED, 3U);
            CBB_ST7735_DrawText(44U, 44U, "SYSTEM", CBB_COLOR_WHITE,
                               CBB_COLOR_RED, 2U);
            CBB_ST7735_DrawText(44U, 64U, "FAULT !", CBB_COLOR_WHITE,
                               CBB_COLOR_RED, 2U);
            CBB_ST7735_DrawText(112U, 96U, "KMH", CBB_COLOR_WHITE,
                               CBB_COLOR_RED, 1U);
        }
        CBB_ST7735_DrawText(8U, 84U, speed, CBB_COLOR_WHITE,
                           CBB_COLOR_RED, 3U);
        return true;
    }

    if (snapshot->state == CBB_STATE_ALARM) {
        if (full_redraw) {
            alert_visible = true;
            CBB_ST7735_Fill(CBB_COLOR_RED);
            CBB_ST7735_DrawText(112U, 96U, "KMH", CBB_COLOR_WHITE,
                               CBB_COLOR_RED, 1U);
            CBB_ST7735_DrawText(8U, 114U, "SW1: MUTE ALARM", CBB_COLOR_YELLOW,
                               CBB_COLOR_RED, 1U);
        }
        if (alert_visible) {
            if (snapshot->latest_event == CBB_EVENT_CRASH) {
                CBB_ST7735_DrawText(50U, 13U, "CRASH", CBB_COLOR_YELLOW,
                                   CBB_COLOR_RED, 2U);
                CBB_ST7735_DrawText(14U, 42U, "DETECTION !", CBB_COLOR_WHITE,
                                   CBB_COLOR_RED, 2U);
            } else if (snapshot->latest_event == CBB_EVENT_OVERSPEED) {
                CBB_ST7735_DrawText(14U, 28U, "OVERSPEED !", CBB_COLOR_YELLOW,
                                   CBB_COLOR_RED, 2U);
            } else if (snapshot->latest_event == CBB_EVENT_HARD_BRAKE) {
                CBB_ST7735_DrawText(8U, 28U, "HARD BRAKE !", CBB_COLOR_WHITE,
                                   CBB_COLOR_RED, 2U);
            } else {
                CBB_ST7735_DrawText(38U, 28U, "ALARM !", CBB_COLOR_WHITE,
                                   CBB_COLOR_RED, 2U);
            }
        } else {
            CBB_ST7735_FillRect(0U, 10U, CBB_TFT_WIDTH, 58U, CBB_COLOR_RED);
        }
        alert_visible = !alert_visible;
        CBB_ST7735_DrawText(8U, 80U, speed, CBB_COLOR_WHITE,
                           CBB_COLOR_RED, 3U);
        return true;
    }

    alert_visible = true;

    if (full_redraw) {
        CBB_ST7735_Fill(CBB_COLOR_BLACK);
        CBB_ST7735_DrawText(5U, 5U, "CAR BLACKBOX", CBB_COLOR_CYAN,
                           CBB_COLOR_BLACK, 2U);
        if (snapshot->screen_index == 1U) {
            CBB_ST7735_DrawText(5U, 34U, "SYSTEM STATUS", CBB_COLOR_WHITE,
                               CBB_COLOR_BLACK, 1U);
            CBB_ST7735_DrawText(5U, 100U, "SPEED", CBB_COLOR_GRAY,
                               CBB_COLOR_BLACK, 1U);
            CBB_ST7735_DrawText(94U, 100U, "KMH", CBB_COLOR_YELLOW,
                               CBB_COLOR_BLACK, 1U);
        } else {
            CBB_ST7735_DrawText(5U, 48U, "SPEED", CBB_COLOR_GRAY,
                               CBB_COLOR_BLACK, 1U);
            CBB_ST7735_DrawText(128U, 105U, "KMH", CBB_COLOR_YELLOW,
                               CBB_COLOR_BLACK, 1U);
        }
    }

    if (snapshot->screen_index == 1U) {
        CBB_ST7735_DrawText(5U, 54U,
                           snapshot->sensor_ok ? "SENSOR OK   " : "SENSOR ERROR",
                           snapshot->sensor_ok ? CBB_COLOR_GREEN : CBB_COLOR_RED,
                           CBB_COLOR_BLACK, 1U);
        CBB_ST7735_DrawText(5U, 72U,
                           snapshot->serial_ok ? "PC UART OK  " : "PC UART ERR ",
                           snapshot->serial_ok ? CBB_COLOR_GREEN : CBB_COLOR_RED,
                           CBB_COLOR_BLACK, 1U);
        CBB_ST7735_DrawText(5U, 86U, time, CBB_COLOR_CYAN,
                           CBB_COLOR_BLACK, 1U);
        CBB_ST7735_DrawText(48U, 100U, speed, CBB_COLOR_WHITE,
                           CBB_COLOR_BLACK, 1U);
        return true;
    }

    (void)snprintf(state_buf, sizeof(state_buf), "%-9s", state_text(snapshot->state));
    CBB_ST7735_DrawText(5U, 29U, state_buf,
                       snapshot->recording ? CBB_COLOR_RED : CBB_COLOR_GREEN,
                       CBB_COLOR_BLACK, 1U);
    CBB_ST7735_DrawText(105U, 29U, time, CBB_COLOR_CYAN,
                       CBB_COLOR_BLACK, 1U);
    CBB_ST7735_DrawText(5U, 65U, speed, CBB_COLOR_WHITE,
                       CBB_COLOR_BLACK, 4U);
    CBB_ST7735_DrawText(5U, 116U,
                       snapshot->recording ? "PC CSV LOG ON" : "PC UART READY",
                       snapshot->recording ? CBB_COLOR_CYAN : CBB_COLOR_GREEN,
                       CBB_COLOR_BLACK, 1U);
    return true;
}
