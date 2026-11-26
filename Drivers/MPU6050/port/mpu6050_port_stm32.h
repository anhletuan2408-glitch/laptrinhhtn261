/**
 * @file mpu6050_port_stm32.h
 * @brief Port I2C cho MPU6050 trên STM32F411 (STM32Cube HAL + FreeRTOS).
 *
 * Cấu hình I2C1 bằng CubeMX (mặc định PB6 = SCL, PB7 = SDA, Fast mode 400 kHz).
 * Bus I2C dùng chung với OLED → truyền mutex chung để hai task không gọi HAL cùng lúc.
 */
#ifndef MPU6050_PORT_STM32_H
#define MPU6050_PORT_STM32_H

#include "mpu6050.h"
#include "stm32f4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Điền bus->write/read/delay_ms/ctx dùng hi2c.
 * - write/read: HAL_I2C_Mem_Write / HAL_I2C_Mem_Read, địa chỉ dev_addr << 1, I2C_MEMADD_SIZE_8BIT,
 *   timeout 50 ms; HAL_OK → 0, lỗi → MPU6050_ERR_BUS.
 * - bus_mutex (SemaphoreHandle_t ép kiểu void*, có thể NULL): nếu khác NULL và scheduler đang chạy thì
 *   xSemaphoreTake(…, pdMS_TO_TICKS(100)) trước mỗi giao dịch và Give sau đó; lấy mutex thất bại → MPU6050_ERR_BUS.
 * - delay_ms: scheduler đang chạy → vTaskDelay(làm tròn lên, tối thiểu 1 tick); chưa chạy → HAL_Delay(ms).
 * Chỉ hỗ trợ một MPU6050 (ngữ cảnh lưu static). Trả 0 nếu OK, MPU6050_ERR_ARG nếu bus/hi2c NULL.
 */
int mpu6050_port_stm32_init(mpu6050_bus_t *bus, I2C_HandleTypeDef *hi2c, void *bus_mutex);

#ifdef __cplusplus
}
#endif

#endif /* MPU6050_PORT_STM32_H */
