#include "hall.h"
#include <stddef.h>

void hall_init(hall_t *h, uint32_t debounce_us)
{
    if (h == NULL) return;
    h->pulse_count = 0;
    h->last_pulse_us = 0;
    h->last_period_us = 0;
    h->debounce_us = debounce_us;
}

void hall_on_pulse(hall_t *h, uint32_t now_us)
{
    uint32_t period;
    if (h == NULL) return;
    if (h->pulse_count == 0) {
        h->pulse_count = 1;
        h->last_pulse_us = now_us;
        h->last_period_us = 0;
        return;
    }
    /* Phép trừ không dấu vẫn đúng khi đồng hồ tràn. */
    period = now_us - h->last_pulse_us;
    if (period < h->debounce_us) return;
    h->last_period_us = period;
    h->last_pulse_us = now_us;
    h->pulse_count++;
}

void hall_get_snapshot(const hall_t *h, hall_snapshot_t *out)
{
    if (h == NULL || out == NULL) return;
    out->pulse_count = h->pulse_count;
    out->last_pulse_us = h->last_pulse_us;
    out->last_period_us = h->last_period_us;
}
