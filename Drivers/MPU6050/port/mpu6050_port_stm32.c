#include "mpu6050_port_stm32.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#define I2C_TIMEOUT_MS 50u
#define MUTEX_TIMEOUT_MS 100u

typedef struct {
    I2C_HandleTypeDef *hi2c;
    SemaphoreHandle_t mutex;
} port_context_t;

static port_context_t port_context;

static int port_transfer(void *ctx, uint8_t dev_addr, uint8_t reg,
                         uint8_t *data, size_t len, bool write)
{
    port_context_t *context = ctx;
    bool locked = false;
    HAL_StatusTypeDef status;

    if (context == NULL || context->hi2c == NULL || data == NULL ||
        len == 0 || len > UINT16_MAX || dev_addr > 0x7fu) {
        return MPU6050_ERR_ARG;
    }
    if (context->mutex != NULL &&
        xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        if (xSemaphoreTake(context->mutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) != pdTRUE) {
            return MPU6050_ERR_BUS;
        }
        locked = true;
    }

    if (write) {
        status = HAL_I2C_Mem_Write(context->hi2c, (uint16_t)(dev_addr << 1),
                                   reg, I2C_MEMADD_SIZE_8BIT, data,
                                   (uint16_t)len, I2C_TIMEOUT_MS);
    } else {
        status = HAL_I2C_Mem_Read(context->hi2c, (uint16_t)(dev_addr << 1),
                                  reg, I2C_MEMADD_SIZE_8BIT, data,
                                  (uint16_t)len, I2C_TIMEOUT_MS);
    }

    /* Trả mutex cả khi HAL báo lỗi; chỉ Give nếu đã Take thành công. */
    if (locked) {
        (void)xSemaphoreGive(context->mutex);
    }
    return status == HAL_OK ? MPU6050_OK : MPU6050_ERR_BUS;
}

static int port_write(void *ctx, uint8_t dev_addr, uint8_t reg,
                      const uint8_t *data, size_t len)
{
    /* HAL nhận con trỏ không const nhưng không sửa bộ đệm truyền. */
    return port_transfer(ctx, dev_addr, reg, (uint8_t *)data, len, true);
}

static int port_read(void *ctx, uint8_t dev_addr, uint8_t reg,
                     uint8_t *data, size_t len)
{
    return port_transfer(ctx, dev_addr, reg, data, len, false);
}

static void port_delay(void *ctx, uint32_t ms)
{
    (void)ctx;
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        uint64_t ticks = ((uint64_t)ms * configTICK_RATE_HZ + 999u) / 1000u;
        /* Làm tròn lên và tránh tràn khi đổi mili giây sang tick. */
        if (ticks == 0) {
            ticks = 1;
        }
        if (ticks >= portMAX_DELAY) {
            ticks = portMAX_DELAY - 1u;
        }
        vTaskDelay((TickType_t)ticks);
    } else {
        HAL_Delay(ms);
    }
}

int mpu6050_port_stm32_init(mpu6050_bus_t *bus, I2C_HandleTypeDef *hi2c,
                           void *bus_mutex)
{
    if (bus == NULL || hi2c == NULL) {
        return MPU6050_ERR_ARG;
    }
    port_context = (port_context_t){
        .hi2c = hi2c,
        .mutex = (SemaphoreHandle_t)bus_mutex
    };
    *bus = (mpu6050_bus_t){
        .write = port_write,
        .read = port_read,
        .delay_ms = port_delay,
        .ctx = &port_context
    };
    return MPU6050_OK;
}
