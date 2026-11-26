#include "speed.h"
#include <stddef.h>

void speed_default_config(speed_config_t *cfg)
{
    if (cfg == NULL) return;
    cfg->wheel_circumference_m = 0.204f;
    cfg->pulses_per_rev = 1;
    cfg->timeout_us = 2000000;
    cfg->ema_alpha = 0.5f;
}

void speed_init(speed_t *s, const speed_config_t *cfg)
{
    speed_config_t config;
    if (s == NULL) return;
    if (cfg == NULL) speed_default_config(&config);
    else config = *cfg;
    if (config.pulses_per_rev == 0) config.pulses_per_rev = 1;
    if (!(config.ema_alpha > 0.0f && config.ema_alpha <= 1.0f))
        config.ema_alpha = 1.0f;
    *s = (speed_t){0};
    s->cfg = config;
}

void speed_update(speed_t *s, const hall_snapshot_t *snap, uint32_t now_us)
{
    uint32_t elapsed, period, dt_us, pulses;
    float per_pulse, raw = 0.0f, old_speed;
    if (s == NULL || snap == NULL) return;
    if (!s->has_prev) {
        s->has_prev = true;
        s->prev_count = snap->pulse_count;
        s->prev_time_us = now_us;
        s->speed_mps = 0.0f;
        s->accel_mps2 = 0.0f;
        return;
    }

    per_pulse = s->cfg.wheel_circumference_m / s->cfg.pulses_per_rev;
    pulses = snap->pulse_count - s->prev_count;
    s->distance_m += pulses * per_pulse;
    elapsed = now_us - snap->last_pulse_us;
    period = snap->last_period_us;
    if (snap->pulse_count != 0 && elapsed < s->cfg.timeout_us && period != 0) {
        /* Chưa có xung mới: tăng chu kỳ để phản ánh xe chậm lại. */
        if (elapsed > period) period = elapsed;
        raw = per_pulse / (period * 1.0e-6f);
    }
    old_speed = s->speed_mps;
    s->speed_mps = raw == 0.0f ? 0.0f :
        s->cfg.ema_alpha * raw + (1.0f - s->cfg.ema_alpha) * old_speed;
    dt_us = now_us - s->prev_time_us;
    if (dt_us != 0)
        s->accel_mps2 = (s->speed_mps - old_speed) / (dt_us * 1.0e-6f);
    s->prev_count = snap->pulse_count;
    s->prev_time_us = now_us;
}

float speed_get_mps(const speed_t *s)
{
    return s == NULL ? 0.0f : s->speed_mps;
}

float speed_get_kmh(const speed_t *s)
{
    return speed_get_mps(s) * 3.6f;
}

float speed_get_accel_mps2(const speed_t *s)
{
    return s == NULL ? 0.0f : s->accel_mps2;
}

float speed_get_distance_m(const speed_t *s)
{
    return s == NULL ? 0.0f : s->distance_m;
}
