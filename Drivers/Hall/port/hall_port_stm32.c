#include "hall_port_stm32.h"

#include <stddef.h>

static hall_t * volatile sensor;
static TIM_HandleTypeDef * volatile timer_us;
static volatile uint16_t hall_pin;

int hall_port_stm32_init(hall_t *h, TIM_HandleTypeDef *htim_us,
                        uint16_t gpio_pin, uint32_t debounce_us)
{
    uint32_t primask;
    HAL_StatusTypeDef status;

    if (h == NULL || htim_us == NULL || gpio_pin == 0) return -1;

    /* Không để EXTI đọc trạng thái đang khởi tạo dở. */
    primask = __get_PRIMASK();
    __disable_irq();
    hall_init(h, debounce_us);
    sensor = h;
    timer_us = htim_us;
    hall_pin = gpio_pin;
    status = HAL_TIM_Base_Start(htim_us);
    if (status != HAL_OK) {
        sensor = NULL;
        timer_us = NULL;
        hall_pin = 0;
    }
    __set_PRIMASK(primask);
    return status == HAL_OK ? 0 : -1;
}

uint32_t hall_port_stm32_micros(void)
{
    TIM_HandleTypeDef *timer = timer_us;
    return timer == NULL ? 0 : (uint32_t)__HAL_TIM_GET_COUNTER(timer);
}

void hall_port_stm32_on_exti(uint16_t gpio_pin)
{
    hall_t *h = sensor;
    if (h == NULL || gpio_pin != hall_pin) return;
    hall_on_pulse(h, hall_port_stm32_micros());
}

void hall_port_stm32_snapshot(hall_snapshot_t *out)
{
    uint32_t primask;
    if (out == NULL) return;

    primask = __get_PRIMASK();
    __disable_irq();
    if (sensor == NULL) {
        *out = (hall_snapshot_t){0};
    } else {
        hall_get_snapshot(sensor, out);
    }
    /* Giữ nguyên trạng thái ngắt của bên gọi. */
    __set_PRIMASK(primask);
}
