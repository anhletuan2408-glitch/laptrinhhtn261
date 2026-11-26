#include "sensor_task.h"

#include <stddef.h>

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "mpu6050_port_stm32.h"
#include "hall_port_stm32.h"

#ifndef SENSOR_LOG
#define SENSOR_LOG(...) ((void)0)
#endif

static mpu6050_t s_mpu;
static hall_t s_hall;
static sensor_core_t s_core;
static SemaphoreHandle_t s_mutex;
static QueueHandle_t s_queue;
static sensor_record_t s_latest;
static bool s_has_record;
static uint32_t s_dropped;
static bool s_started;
static bool s_imu_ready;
static sensor_task_config_t s_cfg;

static uint32_t sensor_now_ms(void)
{
    return (uint32_t)xTaskGetTickCount() * portTICK_PERIOD_MS;
}

static bool init_imu(void)
{
    mpu6050_config_t cfg;
    int result;

    mpu6050_default_config(&cfg);
    cfg.addr = s_cfg.mpu_addr;
    result = mpu6050_port_stm32_init(&cfg.bus, s_cfg.hi2c, s_cfg.i2c_mutex);
    if (result == 0) {
        result = mpu6050_init(&s_mpu, &cfg);
    }
    if (result == MPU6050_OK && s_cfg.calib_samples != 0) {
        result = mpu6050_calibrate(&s_mpu, s_cfg.calib_samples, 10);
    }
    if (result != MPU6050_OK) {
        SENSOR_LOG("MPU chua san sang (%d), thu lai sau 1000 ms", result);
        return false;
    }
    SENSOR_LOG("MPU san sang");
    return true;
}

static void sensor_task_run(void *arg)
{
    TickType_t wake;
    TickType_t period = pdMS_TO_TICKS(s_cfg.period_ms);
    uint32_t last_retry_ms;
    (void)arg;
    if (period == 0) {
        period = 1;
    }
    /* Chỉ truy cập I2C/hiệu chuẩn khi task và scheduler đã chạy. */
    s_imu_ready = init_imu();
    last_retry_ms = sensor_now_ms();
    wake = xTaskGetTickCount();

    for (;;) {
        mpu6050_data_t imu;
        const mpu6050_data_t *sample = NULL;
        hall_snapshot_t snap;
        sensor_record_t rec;
        event_t evt;
        uint32_t now_ms = sensor_now_ms();
        uint32_t now_us;
        bool emitted;

        if (!s_imu_ready && (uint32_t)(now_ms - last_retry_ms) >= 1000u) {
            s_imu_ready = init_imu();
            last_retry_ms = sensor_now_ms();
            /* Tránh chạy bù nhiều mẫu sau thời gian chờ hiệu chuẩn. */
            wake = xTaskGetTickCount();
        }
        if (s_imu_ready) {
            int result = mpu6050_read(&s_mpu, &imu);
            if (result == MPU6050_OK) {
                sample = &imu;
            } else {
                s_imu_ready = false;
                last_retry_ms = sensor_now_ms();
                SENSOR_LOG("Doc MPU loi (%d)", result);
            }
        }
        hall_port_stm32_snapshot(&snap);
        now_us = hall_port_stm32_micros();
        now_ms = sensor_now_ms();
        emitted = sensor_core_step(&s_core, sample, &snap, now_us, now_ms, &rec, &evt);

        xSemaphoreTake(s_mutex, portMAX_DELAY);
        s_latest = rec;
        s_has_record = true;
        xSemaphoreGive(s_mutex);

        if (emitted) {
            if (xQueueSend(s_queue, &evt, 0) != pdTRUE) {
                xSemaphoreTake(s_mutex, portMAX_DELAY);
                ++s_dropped;
                xSemaphoreGive(s_mutex);
                SENSOR_LOG("Queue day, bo su kien");
            }
            SENSOR_LOG("Su kien %s tai %lu ms", event_type_to_string(evt.type),
                       (unsigned long)evt.timestamp_ms);
        }
        vTaskDelayUntil(&wake, period);
    }
}

void sensor_task_default_config(sensor_task_config_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    *cfg = (sensor_task_config_t){0};
    cfg->mpu_addr = MPU6050_ADDR_AD0_LOW;
    cfg->calib_samples = 100;
    cfg->hall_pin = GPIO_PIN_0;
    cfg->hall_debounce_us = 2000;
    cfg->period_ms = 100;
    cfg->stack_words = 512;
    cfg->priority = tskIDLE_PRIORITY + 3;
    speed_default_config(&cfg->speed);
    event_default_config(&cfg->event);
}

static void release_rtos_objects(void)
{
    if (s_queue != NULL) {
        vQueueDelete(s_queue);
        s_queue = NULL;
    }
    if (s_mutex != NULL) {
        vSemaphoreDelete(s_mutex);
        s_mutex = NULL;
    }
}

int sensor_task_start(const sensor_task_config_t *cfg)
{
    BaseType_t result;
    if (cfg == NULL || cfg->hi2c == NULL || cfg->htim_us == NULL ||
        s_started || cfg->period_ms == 0 || cfg->stack_words == 0) {
        return -1;
    }
    s_cfg = *cfg;
    s_has_record = false;
    s_dropped = 0;
    s_mutex = xSemaphoreCreateMutex();
    if (s_mutex == NULL) {
        SENSOR_LOG("Khong tao duoc mutex");
        return -1;
    }
    s_queue = xQueueCreate(SENSOR_EVENT_QUEUE_LEN, sizeof(event_t));
    if (s_queue == NULL) {
        SENSOR_LOG("Khong tao duoc queue");
        release_rtos_objects();
        return -1;
    }
    if (hall_port_stm32_init(&s_hall, cfg->htim_us, cfg->hall_pin,
                             cfg->hall_debounce_us) != 0) {
        SENSOR_LOG("Khoi tao Hall loi");
        release_rtos_objects();
        return -1;
    }
    sensor_core_init(&s_core, &cfg->speed, &cfg->event);
    result = xTaskCreate(sensor_task_run, "sensor", cfg->stack_words,
                         NULL, cfg->priority, NULL);
    if (result != pdPASS) {
        SENSOR_LOG("Khong tao duoc task");
        release_rtos_objects();
        return -1;
    }
    s_started = true;
    SENSOR_LOG("Task chay voi chu ky %lu ms", (unsigned long)cfg->period_ms);
    return 0;
}

bool sensor_get_latest(sensor_record_t *out)
{
    bool available;
    if (!s_started || out == NULL) {
        return false;
    }
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    available = s_has_record;
    if (available) {
        *out = s_latest;
    }
    xSemaphoreGive(s_mutex);
    return available;
}

void *sensor_get_event_queue(void)
{
    return s_started ? (void *)s_queue : NULL;
}

uint32_t sensor_get_dropped_events(void)
{
    uint32_t dropped;
    if (!s_started) {
        return 0;
    }
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    dropped = s_dropped;
    xSemaphoreGive(s_mutex);
    return dropped;
}
