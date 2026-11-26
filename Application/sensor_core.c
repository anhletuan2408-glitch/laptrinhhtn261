#include "sensor_core.h"

#include <stddef.h>

void sensor_core_init(sensor_core_t *c, const speed_config_t *speed_cfg,
                      const event_config_t *event_cfg)
{
    speed_config_t default_speed;
    event_config_t default_event;
    if (c == NULL) {
        return;
    }
    if (speed_cfg == NULL) {
        speed_default_config(&default_speed);
        speed_cfg = &default_speed;
    }
    if (event_cfg == NULL) {
        event_default_config(&default_event);
        event_cfg = &default_event;
    }
    speed_init(&c->speed, speed_cfg);
    event_detector_init(&c->detector, event_cfg);
}

bool sensor_core_step(sensor_core_t *c, const mpu6050_data_t *imu,
                      const hall_snapshot_t *snap, uint32_t now_us,
                      uint32_t now_ms, sensor_record_t *rec, event_t *evt)
{
    event_input_t input;
    event_t detected;
    bool emitted;

    if (c == NULL || snap == NULL || rec == NULL) {
        return false;
    }

    *rec = (sensor_record_t){0};
    rec->timestamp_ms = now_ms;
    rec->az_g = 1.0f;
    rec->event = EVT_NONE;
    if (imu != NULL) {
        rec->imu_ok = true;
        rec->ax_g = imu->ax_g;
        rec->ay_g = imu->ay_g;
        rec->az_g = imu->az_g;
        rec->gx_dps = imu->gx_dps;
        rec->gy_dps = imu->gy_dps;
        rec->gz_dps = imu->gz_dps;
        rec->temp_c = imu->temp_c;
    }

    speed_update(&c->speed, snap, now_us);
    rec->speed_kmh = speed_get_kmh(&c->speed);
    rec->accel_mps2 = speed_get_accel_mps2(&c->speed);
    rec->distance_m = speed_get_distance_m(&c->speed);
    input.timestamp_ms = now_ms;
    input.ax_g = rec->ax_g;
    input.ay_g = rec->ay_g;
    input.az_g = rec->az_g;
    input.speed_kmh = rec->speed_kmh;
    /* Luôn cấp bộ đệm, kể cả khi người gọi không cần nội dung sự kiện. */
    emitted = event_detector_update(&c->detector, &input, &detected);
    if (emitted) {
        rec->event = detected.type;
        if (evt != NULL) {
            *evt = detected;
        }
    }
    return emitted;
}
