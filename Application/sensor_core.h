/**
 * @file sensor_core.h
 * @brief Ghép MPU6050 + Hall + Speed + EventDetection thành một bước xử lý (C thuần, test được trên PC).
 *
 * sensor_task.c (FreeRTOS) gọi sensor_core_step() mỗi chu kỳ 100 ms.
 */
#ifndef SENSOR_CORE_H
#define SENSOR_CORE_H

#include <stdbool.h>
#include <stdint.h>

#include "event_detection.h"
#include "hall.h"
#include "mpu6050.h"
#include "speed.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Một bản ghi hành trình — nhánh Logger ghi ra CSV, nhánh OLED hiển thị. */
typedef struct {
    uint32_t     timestamp_ms;   /* ms từ lúc khởi động */
    float        speed_kmh;      /* tốc độ bánh xe */
    float        accel_mps2;     /* gia tốc dọc tính từ tốc độ bánh xe */
    float        distance_m;
    float        ax_g, ay_g, az_g;
    float        gx_dps, gy_dps, gz_dps;
    float        temp_c;
    bool         imu_ok;         /* false → các trường IMU bằng 0, az_g = 1.0 */
    event_type_t event;          /* sự kiện phát hiện ở chính mẫu này, EVT_NONE nếu không có */
} sensor_record_t;

typedef struct {
    speed_t          speed;
    event_detector_t detector;
} sensor_core_t;

void sensor_core_init(sensor_core_t *c, const speed_config_t *speed_cfg, const event_config_t *event_cfg);

/**
 * Một chu kỳ xử lý.
 * imu == NULL nghĩa là đọc IMU lỗi: rec->imu_ok = false, ax=ay=0, az=1 (không gây sự kiện giả),
 * gyro = 0, temp = 0.
 * Luôn gọi speed_update(snap, now_us) rồi event_detector_update với speed_kmh mới.
 * now_ms dùng làm rec->timestamp_ms và timestamp của sự kiện.
 * Trả true và ghi *evt (nếu evt != NULL) khi có sự kiện; rec->event = loại sự kiện hoặc EVT_NONE.
 * c/snap/rec NULL → false.
 */
bool sensor_core_step(sensor_core_t *c,
                      const mpu6050_data_t *imu,
                      const hall_snapshot_t *snap,
                      uint32_t now_us,
                      uint32_t now_ms,
                      sensor_record_t *rec,
                      event_t *evt);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_CORE_H */
