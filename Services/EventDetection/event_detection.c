#include "event_detection.h"

#include <math.h>
#include <stddef.h>
#include "../../Core/board_config.h"

static uint32_t last_evt_ms = 0;
static bool has_evt = false;
static uint32_t last_crash_ms = 0;
static bool has_crash = false;

static bool ema_init = false;
static float ax_ema = 0.0f;
static uint8_t brake_cnt = 0;
static uint8_t roll_cnt = 0;

void CBB_EventDetection_Reset(void)
{
    last_evt_ms = 0;
    has_evt = false;
    last_crash_ms = 0;
    has_crash = false;
    ema_init = false;
    ax_ema = 0.0f;
    brake_cnt = 0;
    roll_cnt = 0;
}

bool CBB_EventDetection_Evaluate(const CBB_SensorSample *sample,
                                 CBB_DetectedEvent *event)
{
    float ax, dyn_g;
    bool crash_g, crash_gyro, rollover;
    bool in_rearm, crash_rearm;

    if (sample == NULL || event == NULL) return false;

    // loc EMA truc X de bat phanh gap
    ax = sample->accel_x_g - CBB_ACCEL_X_BIAS_G;
    if (!ema_init) {
        ax_ema = ax;
        ema_init = true;
    } else {
        ax_ema += CBB_ACCEL_FILTER_ALPHA * (ax - ax_ema);
    }

    if (ax_ema <= CBB_HARD_BRAKE_X_G) {
        if (brake_cnt < CBB_HARD_BRAKE_CONFIRM_SAMPLES) brake_cnt++;
    } else {
        brake_cnt = 0;
    }

    // kiem tra lat xe theo pitch / roll
    rollover = (fabsf(sample->pitch_deg) >= CBB_ROLLOVER_ANGLE_DEG) ||
               (fabsf(sample->roll_deg) >= CBB_ROLLOVER_ANGLE_DEG);
    if (rollover) {
        if (roll_cnt < CBB_ROLLOVER_CONFIRM_SAMPLES) roll_cnt++;
    } else {
        roll_cnt = 0;
    }

    in_rearm = has_evt && ((uint32_t)(sample->timestamp_ms - last_evt_ms) < CBB_EVENT_REARM_MS);
    crash_rearm = has_crash && ((uint32_t)(sample->timestamp_ms - last_crash_ms) < CBB_EVENT_REARM_MS);

    dyn_g = fabsf(sample->accel_magnitude_g - 1.0f);
    crash_g = (dyn_g >= CBB_CRASH_DELTA_G);
    crash_gyro = (dyn_g >= CBB_CRASH_COMBO_DELTA_G) &&
                 (sample->gyro_magnitude_dps >= CBB_CRASH_COMBO_GYRO_DPS);

    // uu tien bao crash (khong bi chan boi rearm cua hard brake)
    if (crash_g || crash_gyro || (roll_cnt >= CBB_ROLLOVER_CONFIRM_SAMPLES)) {
        if (crash_rearm) return false;
        event->type = CBB_EVENT_CRASH;
        last_crash_ms = sample->timestamp_ms;
        has_crash = true;
    } else if (!in_rearm && (brake_cnt >= CBB_HARD_BRAKE_CONFIRM_SAMPLES)) {
        event->type = CBB_EVENT_HARD_BRAKE;
    } else {
        return false;
    }

    event->timestamp_ms = sample->timestamp_ms;
    event->sample = *sample;
    last_evt_ms = sample->timestamp_ms;
    has_evt = true;
    brake_cnt = 0;
    roll_cnt = 0;
    return true;
}
