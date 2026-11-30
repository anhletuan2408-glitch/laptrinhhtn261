#include "i2c_reg.h"

#include "../../Core/board_config.h"
#include "../../Core/reg_gpio.h"

#define I2C_TIMEOUT_LOOPS  200000UL
#define I2C_STOP_LOOPS     50000UL
#define I2C_SR1_ERR_MASK   (I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO)

static void short_delay(void)
{
    volatile uint32_t count = 100U;
    while (count-- != 0U) __NOP();
}

static void configure_peripheral(void)
{
    uint32_t pclk_mhz = CBB_APB1_CLOCK_HZ / 1000000U;
    CBB_I2C->CR1 = I2C_CR1_SWRST;
    CBB_I2C->CR1 = 0U;
    CBB_I2C->CR2 = pclk_mhz & I2C_CR2_FREQ;
    CBB_I2C->CCR = I2C_CCR_FS | I2C_CCR_DUTY |
                   (CBB_APB1_CLOCK_HZ / (25U * CBB_I2C_CLOCK_HZ));
    CBB_I2C->TRISE = ((pclk_mhz * 300U) / 1000U) + 1U;
    /* bat PE truoc roi moi bat ACK */
    CBB_I2C->CR1 = I2C_CR1_PE;
    CBB_I2C->CR1 |= I2C_CR1_ACK;
}

static bool wait_stop_clear(void)
{
    uint32_t timeout = I2C_STOP_LOOPS;
    while ((CBB_I2C->CR1 & I2C_CR1_STOP) != 0U) {
        if (--timeout == 0U) {
            return false;
        }
    }
    return true;
}

static bool wait_flag(volatile uint32_t *reg, uint32_t mask, bool set)
{
    uint32_t timeout = I2C_TIMEOUT_LOOPS;
    while (((*reg & mask) != 0U) != set) {
        if (reg == &CBB_I2C->SR1) {
            uint32_t err = CBB_I2C->SR1 & I2C_SR1_ERR_MASK;
            if (err != 0U) {
                CBB_I2C->SR1 = ~err;
                return false;
            }
        }
        if (--timeout == 0U) {
            return false;
        }
    }
    return true;
}

static void abort_transfer(void)
{
    uint32_t pulse;
    CBB_I2C->CR1 &= ~I2C_CR1_PE;

    /* keo SCL/SDA len cao truoc khi chuyen sang output tranh glitch */
    CBB_GPIO_Write(CBB_I2C_GPIO, CBB_I2C_SCL_PIN, true);
    CBB_GPIO_Write(CBB_I2C_GPIO, CBB_I2C_SDA_PIN, true);
    CBB_GPIO_Mode(CBB_I2C_GPIO, CBB_I2C_SCL_PIN, 1U);
    CBB_GPIO_Mode(CBB_I2C_GPIO, CBB_I2C_SDA_PIN, 1U);
    for (pulse = 0U; pulse < 9U; ++pulse) {
        CBB_GPIO_Write(CBB_I2C_GPIO, CBB_I2C_SCL_PIN, false);
        short_delay();
        CBB_GPIO_Write(CBB_I2C_GPIO, CBB_I2C_SCL_PIN, true);
        short_delay();
        if (CBB_GPIO_Read(CBB_I2C_GPIO, CBB_I2C_SDA_PIN)) break;
    }
    CBB_GPIO_Write(CBB_I2C_GPIO, CBB_I2C_SDA_PIN, false);
    short_delay();
    CBB_GPIO_Write(CBB_I2C_GPIO, CBB_I2C_SCL_PIN, true);
    short_delay();
    CBB_GPIO_Write(CBB_I2C_GPIO, CBB_I2C_SDA_PIN, true);
    short_delay();
    CBB_GPIO_Mode(CBB_I2C_GPIO, CBB_I2C_SCL_PIN, 2U);
    CBB_GPIO_Mode(CBB_I2C_GPIO, CBB_I2C_SDA_PIN, 2U);
    CBB_GPIO_AF(CBB_I2C_GPIO, CBB_I2C_SCL_PIN, 4U);
    CBB_GPIO_AF(CBB_I2C_GPIO, CBB_I2C_SDA_PIN, 4U);
    configure_peripheral();
}

static void handle_error(void)
{
    /* thu gui STOP truoc; chi reset bus 9 xung neu van bi ket BUSY */
    CBB_I2C->CR1 |= I2C_CR1_STOP;
    if (!wait_stop_clear() ||
        !wait_flag(&CBB_I2C->SR2, I2C_SR2_BUSY, false)) {
        abort_transfer();
        return;
    }
    CBB_I2C->CR1 = (CBB_I2C->CR1 & ~I2C_CR1_POS) | I2C_CR1_ACK;
}

static bool start_address(uint8_t address, bool read)
{
    if (!wait_stop_clear()) {
        return false;
    }
    CBB_I2C->CR1 |= I2C_CR1_START;
    if (!wait_flag(&CBB_I2C->SR1, I2C_SR1_SB, true)) {
        return false;
    }
    CBB_I2C->DR = (uint32_t)((address << 1U) | (read ? 1U : 0U));
    if (!wait_flag(&CBB_I2C->SR1, I2C_SR1_ADDR, true)) {
        return false;
    }
    return true;
}

bool CBB_I2C_Init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    (void)RCC->APB1ENR;

    CBB_GPIO_Mode(CBB_I2C_GPIO, CBB_I2C_SCL_PIN, 2U);
    CBB_GPIO_Mode(CBB_I2C_GPIO, CBB_I2C_SDA_PIN, 2U);
    CBB_GPIO_AF(CBB_I2C_GPIO, CBB_I2C_SCL_PIN, 4U);
    CBB_GPIO_AF(CBB_I2C_GPIO, CBB_I2C_SDA_PIN, 4U);
    CBB_I2C_GPIO->OTYPER |= (1UL << CBB_I2C_SCL_PIN) |
                            (1UL << CBB_I2C_SDA_PIN);
    CBB_I2C_GPIO->OSPEEDR |= (3UL << (CBB_I2C_SCL_PIN * 2U)) |
                             (3UL << (CBB_I2C_SDA_PIN * 2U));
    CBB_GPIO_Pull(CBB_I2C_GPIO, CBB_I2C_SCL_PIN, 1U);
    CBB_GPIO_Pull(CBB_I2C_GPIO, CBB_I2C_SDA_PIN, 1U);

    configure_peripheral();
    return true;
}

bool CBB_I2C_Write(uint8_t address, const uint8_t *data, size_t length)
{
    size_t i;
    if ((data == NULL) || (length == 0U)) {
        return false;
    }
    if (!wait_flag(&CBB_I2C->SR2, I2C_SR2_BUSY, false) ||
        !start_address(address, false)) {
        handle_error();
        return false;
    }
    (void)CBB_I2C->SR1;
    (void)CBB_I2C->SR2;
    for (i = 0U; i < length; ++i) {
        if (!wait_flag(&CBB_I2C->SR1, I2C_SR1_TXE, true)) {
            handle_error();
            return false;
        }
        CBB_I2C->DR = data[i];
    }
    if (!wait_flag(&CBB_I2C->SR1, I2C_SR1_BTF, true)) {
        handle_error();
        return false;
    }
    CBB_I2C->CR1 |= I2C_CR1_STOP;
    return true;
}

bool CBB_I2C_WriteReg(uint8_t address, uint8_t reg,
                      const uint8_t *data, size_t length)
{
    size_t i;
    if ((length > 0U) && (data == NULL)) {
        return false;
    }
    if (!wait_flag(&CBB_I2C->SR2, I2C_SR2_BUSY, false) ||
        !start_address(address, false)) {
        handle_error();
        return false;
    }
    (void)CBB_I2C->SR1;
    (void)CBB_I2C->SR2;
    CBB_I2C->DR = reg;
    for (i = 0U; i < length; ++i) {
        if (!wait_flag(&CBB_I2C->SR1, I2C_SR1_TXE, true)) {
            handle_error();
            return false;
        }
        CBB_I2C->DR = data[i];
    }
    if (!wait_flag(&CBB_I2C->SR1, I2C_SR1_BTF, true)) {
        handle_error();
        return false;
    }
    CBB_I2C->CR1 |= I2C_CR1_STOP;
    return true;
}

bool CBB_I2C_ReadReg(uint8_t address, uint8_t reg,
                     uint8_t *data, size_t length)
{
    size_t i;
    uint32_t primask;
    if ((data == NULL) || (length == 0U)) {
        return false;
    }
    if (!wait_flag(&CBB_I2C->SR2, I2C_SR2_BUSY, false) ||
        !start_address(address, false)) {
        handle_error();
        return false;
    }
    (void)CBB_I2C->SR1;
    (void)CBB_I2C->SR2;
    CBB_I2C->DR = reg;
    if (!wait_flag(&CBB_I2C->SR1, I2C_SR1_BTF, true) ||
        !start_address(address, true)) {
        handle_error();
        return false;
    }

    if (length == 1U) {
        CBB_I2C->CR1 &= ~I2C_CR1_ACK;
        primask = __get_PRIMASK();
        __disable_irq();
        (void)CBB_I2C->SR1;
        (void)CBB_I2C->SR2;
        CBB_I2C->CR1 |= I2C_CR1_STOP;
        if (primask == 0U) __enable_irq();
        if (!wait_flag(&CBB_I2C->SR1, I2C_SR1_RXNE, true)) {
            handle_error();
            return false;
        }
        data[0] = (uint8_t)CBB_I2C->DR;
    } else if (length == 2U) {
        CBB_I2C->CR1 |= I2C_CR1_POS;
        CBB_I2C->CR1 &= ~I2C_CR1_ACK;
        primask = __get_PRIMASK();
        __disable_irq();
        (void)CBB_I2C->SR1;
        (void)CBB_I2C->SR2;
        if (primask == 0U) __enable_irq();
        if (!wait_flag(&CBB_I2C->SR1, I2C_SR1_BTF, true)) {
            handle_error();
            return false;
        }
        CBB_I2C->CR1 |= I2C_CR1_STOP;
        data[0] = (uint8_t)CBB_I2C->DR;
        data[1] = (uint8_t)CBB_I2C->DR;
    } else {
        size_t remaining = length;
        CBB_I2C->CR1 |= I2C_CR1_ACK;
        (void)CBB_I2C->SR1;
        (void)CBB_I2C->SR2;
        i = 0U;
        while (remaining > 3U) {
            if (!wait_flag(&CBB_I2C->SR1, I2C_SR1_RXNE, true)) {
                handle_error();
                return false;
            }
            data[i++] = (uint8_t)CBB_I2C->DR;
            remaining--;
        }
        if (!wait_flag(&CBB_I2C->SR1, I2C_SR1_BTF, true)) {
            handle_error();
            return false;
        }
        CBB_I2C->CR1 &= ~I2C_CR1_ACK;
        data[i++] = (uint8_t)CBB_I2C->DR;
        remaining--;
        if (!wait_flag(&CBB_I2C->SR1, I2C_SR1_BTF, true)) {
            handle_error();
            return false;
        }
        CBB_I2C->CR1 |= I2C_CR1_STOP;
        data[i++] = (uint8_t)CBB_I2C->DR;
        remaining--;
        data[i] = (uint8_t)CBB_I2C->DR;
        remaining--;
        (void)remaining;
    }

    /* cho STOP tu xoa truoc khi ghi lai CR1 (RM0383) */
    (void)wait_stop_clear();
    CBB_I2C->CR1 = (CBB_I2C->CR1 & ~I2C_CR1_POS) | I2C_CR1_ACK;
    return true;
}
