#ifndef CBB_REG_GPIO_H
#define CBB_REG_GPIO_H

#include <stdbool.h>
#include <stdint.h>
#include "stm32f411xe.h"

static inline void CBB_GPIO_Mode(GPIO_TypeDef *gpio, uint32_t pin,
                                 uint32_t mode)
{
    gpio->MODER = (gpio->MODER & ~(3UL << (pin * 2U))) |
                  ((mode & 3UL) << (pin * 2U));
}

static inline void CBB_GPIO_Pull(GPIO_TypeDef *gpio, uint32_t pin,
                                 uint32_t pull)
{
    gpio->PUPDR = (gpio->PUPDR & ~(3UL << (pin * 2U))) |
                  ((pull & 3UL) << (pin * 2U));
}

static inline void CBB_GPIO_AF(GPIO_TypeDef *gpio, uint32_t pin, uint32_t af)
{
    uint32_t index = pin >> 3U;
    uint32_t shift = (pin & 7U) * 4U;
    gpio->AFR[index] = (gpio->AFR[index] & ~(0xFUL << shift)) |
                       ((af & 0xFUL) << shift);
}

static inline void CBB_GPIO_Write(GPIO_TypeDef *gpio, uint32_t pin, bool high)
{
    gpio->BSRR = high ? (1UL << pin) : (1UL << (pin + 16U));
}

static inline bool CBB_GPIO_Read(GPIO_TypeDef *gpio, uint32_t pin)
{
    return (gpio->IDR & (1UL << pin)) != 0U;
}

#endif
