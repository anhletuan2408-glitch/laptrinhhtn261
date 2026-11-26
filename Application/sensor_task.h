/**
 * @file sensor_task.h
 * @brief Task FreeRTOS của nhánh Sensor (lớp Application, chỉ build trên STM32F411 + STM32Cube HAL + FreeRTOS).
 *
 * Mỗi period_ms (mặc định 100 ms): đọc MPU6050, lấy snapshot Hall, gọi sensor_core_step(),
 * cập nhật bản ghi mới nhất (bảo vệ bằng mutex) và đẩy event_t vào queue khi có sự kiện.
 * Nhánh System-RTOS / Storage-HMI chỉ cần các hàm dưới đây.
 * Dùng API FreeRTOS gốc (FreeRTOS.h, task.h, queue.h, semphr.h) — chạy được với cả CMSIS-RTOS v1/v2 của CubeMX.
 */
#ifndef SENSOR_TASK_H
#define SENSOR_TASK_H

#include <stdbool.h>
#include <stdint.h>

#include "event_detection.h"
#include "sensor_core.h"
#include "speed.h"
#include "stm32f4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SENSOR_EVENT_QUEUE_LEN 8

typedef struct {
    /* MPU6050 trên I2C (handle do CubeMX sinh, vd &hi2c1) */
    I2C_HandleTypeDef *hi2c;
    void              *i2c_mutex;      /* SemaphoreHandle_t dùng chung với OLED; NULL nếu không chia sẻ bus */
    uint8_t            mpu_addr;       /* mặc định 0x68 */
    uint16_t           calib_samples;  /* mặc định 100; 0 = bỏ qua hiệu chuẩn */

    /* Hall */
    TIM_HandleTypeDef *htim_us;        /* timer 1 MHz 32 bit, vd &htim2 */
    uint16_t           hall_pin;       /* mặc định GPIO_PIN_0 (PB0) */
    uint32_t           hall_debounce_us; /* mặc định 2000 */

    /* Task */
    uint32_t period_ms;                /* mặc định 100 */
    uint16_t stack_words;              /* mặc định 512 (word = 4 byte) */
    uint32_t priority;                 /* mặc định tskIDLE_PRIORITY + 3 */

    speed_config_t speed;              /* speed_default_config() */
    event_config_t event;              /* event_default_config() */
} sensor_task_config_t;

/** Giá trị mặc định; hi2c / htim_us / i2c_mutex = NULL — người gọi phải gán hi2c và htim_us. */
void sensor_task_default_config(sensor_task_config_t *cfg);

/**
 * Tạo mutex, queue, khởi tạo Hall (hall_port_stm32_init) rồi tạo task. Không chặn:
 * việc init + hiệu chuẩn MPU6050 diễn ra ở đầu task (xe phải đứng yên ~1 s sau khi khởi động).
 * Gọi được trước hoặc sau khi scheduler chạy.
 * Trả 0 nếu OK; âm nếu lỗi (cfg/hi2c/htim_us NULL, period_ms == 0, đã start rồi,
 * tạo mutex/queue/task lỗi, Hall init lỗi).
 * Không tìm thấy MPU6050 KHÔNG phải lỗi: task vẫn chạy với imu_ok=false và thử init lại mỗi 1 s.
 */
int sensor_task_start(const sensor_task_config_t *cfg);

/** Chép bản ghi mới nhất. false nếu chưa start hoặc chưa có mẫu nào. Không gọi từ ISR. */
bool sensor_get_latest(sensor_record_t *out);

/** QueueHandle_t (ép kiểu void*) chứa event_t; NULL nếu chưa start. */
void *sensor_get_event_queue(void);

/** Số sự kiện bị bỏ vì queue đầy. */
uint32_t sensor_get_dropped_events(void);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_TASK_H */
