#include "event_detection.h"

#include <math.h>
#include <stddef.h>

void event_default_config(event_config_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    cfg->brake_threshold_g = 0.45f;
    cfg->brake_min_duration_ms = 200;
    cfg->brake_min_speed_kmh = 2.0f;
    cfg->crash_threshold_g = 2.5f;
    cfg->cooldown_ms = 2000;
}

void event_detector_init(event_detector_t *d, const event_config_t *cfg)
{
    event_config_t config;

    if (d == NULL) {
        return;
    }
    /* Sao chép trước khi reset để chấp nhận cả cfg = &d->cfg. */
    if (cfg != NULL) {
        config = *cfg;
    } else {
        event_default_config(&config);
    }
    *d = (event_detector_t){0};
    d->cfg = config;
}

bool event_detector_update(event_detector_t *d, const event_input_t *in,
                           event_t *out)
{
    float dynamic_g;
    float vertical_g;
    bool cooldown;

    if (d == NULL || in == NULL || out == NULL) {
        return false;
    }

    /* Theo dõi đợt phanh cả khi đang trong cooldown. */
    if (in->ax_g <= -d->cfg.brake_threshold_g) {
        float peak_g = fabsf(in->ax_g);
        if (!d->braking) {
            d->braking = true;
            d->brake_reported = false;
            d->brake_start_ms = in->timestamp_ms;
            d->brake_start_speed_kmh = in->speed_kmh;
            d->brake_peak_g = peak_g;
        } else if (peak_g > d->brake_peak_g) {
            d->brake_peak_g = peak_g;
        }
    } else {
        d->braking = false;
        d->brake_reported = false;
    }

    cooldown = d->has_last_event &&
        (uint32_t)(in->timestamp_ms - d->last_event_ms) < d->cfg.cooldown_ms;
    if (cooldown) {
        return false;
    }

    vertical_g = in->az_g - 1.0f;
    dynamic_g = sqrtf(in->ax_g * in->ax_g + in->ay_g * in->ay_g +
                      vertical_g * vertical_g);
    if (dynamic_g >= d->cfg.crash_threshold_g) {
        *out = (event_t){EVT_CRASH, in->timestamp_ms, dynamic_g, in->speed_kmh};
        d->brake_reported = true;
    } else if (d->braking && !d->brake_reported &&
               (uint32_t)(in->timestamp_ms - d->brake_start_ms) >=
                   d->cfg.brake_min_duration_ms &&
               d->brake_start_speed_kmh >= d->cfg.brake_min_speed_kmh) {
        *out = (event_t){EVT_HARD_BRAKE, in->timestamp_ms, d->brake_peak_g,
                        d->brake_start_speed_kmh};
        d->brake_reported = true;
    } else {
        return false;
    }

    d->has_last_event = true;
    d->last_event_ms = in->timestamp_ms;
    return true;
}

const char *event_type_to_string(event_type_t type)
{
    switch (type) {
    case EVT_NONE:       return "NONE";
    case EVT_HARD_BRAKE: return "HARD_BRAKE";
    case EVT_CRASH:      return "CRASH";
    case EVT_USER_MARK:  return "USER_MARK";
    default:            return "UNKNOWN";
    }
}
