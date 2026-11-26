/**
 * @file hall_port_stm32.h
 * @brief Port EXTI + timer µs cho cảm biến Hall trên STM32F411 (STM32Cube HAL).
 *
 * CubeMX:
 * - Chân Hall (mặc định PB0) = GPIO_EXTI, Falling edge (A3144/KY-003 kéo xuống khi có nam châm), Pull-up.
 *   Bật ngắt EXTI line tương ứng trong NVIC.
 * - TIM2 (timer 32 bit của F411) chạy tự do ở 1 MHz: Prescaler = (xung clock TIM2 / 1 MHz) - 1
 *   (100 MHz → 99), Period = 0xFFFFFFFF. Bộ đếm tràn sau 2^32 µs, khớp số học uint32_t của lõi.
 *
 * Trong HAL_GPIO_EXTI_Callback(GPIO_Pin) (do nhánh System viết, dùng chung với nút nhấn) gọi
 * hall_port_stm32_on_exti(GPIO_Pin).
 */
#ifndef HALL_PORT_STM32_H
#define HALL_PORT_STM32_H

#include <stdint.h>

#include "hall.h"
#include "stm32f4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * hall_init(h, debounce_us), lưu h / gpio_pin / htim_us vào biến static rồi HAL_TIM_Base_Start(htim_us).
 * Trả 0 nếu OK; -1 nếu h hoặc htim_us NULL, gpio_pin == 0, hoặc HAL_TIM_Base_Start lỗi.
 */
int hall_port_stm32_init(hall_t *h, TIM_HandleTypeDef *htim_us, uint16_t gpio_pin, uint32_t debounce_us);

/** Thời điểm hiện tại (µs) = __HAL_TIM_GET_COUNTER(htim_us); 0 nếu chưa init. Gọi được từ ISR. */
uint32_t hall_port_stm32_micros(void);

/** Gọi từ HAL_GPIO_EXTI_Callback. Bỏ qua nếu gpio_pin khác chân Hall hoặc chưa init. */
void hall_port_stm32_on_exti(uint16_t gpio_pin);

/**
 * Snapshot an toàn với ISR: lưu PRIMASK, __disable_irq(), hall_get_snapshot(), khôi phục PRIMASK.
 * Chưa init → out được ghi toàn 0. out NULL → không làm gì.
 */
void hall_port_stm32_snapshot(hall_snapshot_t *out);

#ifdef __cplusplus
}
#endif

#endif /* HALL_PORT_STM32_H */
