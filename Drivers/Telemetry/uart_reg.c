#include "uart_reg.h"

#include <stdint.h>
#include "../../Core/board_config.h"
#include "../../Core/reg_gpio.h"

#define CBB_UART_TIMEOUT_LOOPS  200000UL
#define CBB_UART_RX_BUFFER_SIZE     128U

static volatile uint8_t s_rx_buffer[CBB_UART_RX_BUFFER_SIZE];
static volatile uint16_t s_rx_head;
static volatile uint16_t s_rx_tail;

static bool wait_status(uint32_t mask)
{
    uint32_t timeout = CBB_UART_TIMEOUT_LOOPS;
    while ((CBB_TELEMETRY_USART->SR & mask) == 0U) {
        if (--timeout == 0U) return false;
    }
    return true;
}

void CBB_UART_Init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    (void)RCC->APB1ENR;

    CBB_GPIO_Mode(CBB_TELEMETRY_GPIO, CBB_TELEMETRY_TX_PIN, 2U);
    CBB_GPIO_Mode(CBB_TELEMETRY_GPIO, CBB_TELEMETRY_RX_PIN, 2U);
    CBB_GPIO_AF(CBB_TELEMETRY_GPIO, CBB_TELEMETRY_TX_PIN, 7U);
    CBB_GPIO_AF(CBB_TELEMETRY_GPIO, CBB_TELEMETRY_RX_PIN, 7U);
    CBB_GPIO_Pull(CBB_TELEMETRY_GPIO, CBB_TELEMETRY_RX_PIN, 1U);

    s_rx_head = 0U;
    s_rx_tail = 0U;
    CBB_TELEMETRY_USART->CR1 = 0U;
    CBB_TELEMETRY_USART->CR2 = 0U;
    CBB_TELEMETRY_USART->CR3 = 0U;
    CBB_TELEMETRY_USART->BRR =
        (CBB_APB1_CLOCK_HZ + (CBB_TELEMETRY_BAUD / 2U)) /
        CBB_TELEMETRY_BAUD;
    CBB_TELEMETRY_USART->CR1 = USART_CR1_TE | USART_CR1_RE |
                               USART_CR1_RXNEIE | USART_CR1_UE;
    NVIC_SetPriority(USART2_IRQn, 6U);
    NVIC_EnableIRQ(USART2_IRQn);
}

bool CBB_UART_Write(const char *data, size_t length)
{
    size_t i;
    if (data == NULL) return false;
    for (i = 0U; i < length; ++i) {
        if (!wait_status(USART_SR_TXE)) return false;
        CBB_TELEMETRY_USART->DR = (uint8_t)data[i];
    }
    return wait_status(USART_SR_TC);
}

bool CBB_UART_ReadByte(uint8_t *value)
{
    uint32_t primask;
    if (value == NULL) return false;
    primask = __get_PRIMASK();
    __disable_irq();
    if (s_rx_head == s_rx_tail) {
        if (primask == 0U) __enable_irq();
        return false;
    }
    *value = s_rx_buffer[s_rx_tail];
    s_rx_tail = (uint16_t)((s_rx_tail + 1U) % CBB_UART_RX_BUFFER_SIZE);
    if (primask == 0U) __enable_irq();
    return true;
}

void USART2_IRQHandler(void)
{
    uint32_t status = CBB_TELEMETRY_USART->SR;
    /* Luon doc SR roi DR de xoa co loi ORE/FE/NE/PE; chi luu byte hop le */
    if ((status & (USART_SR_RXNE | USART_SR_ORE |
                   USART_SR_FE | USART_SR_NE | USART_SR_PE)) != 0U) {
        uint8_t value = (uint8_t)CBB_TELEMETRY_USART->DR;
        if (((status & USART_SR_RXNE) != 0U) &&
            ((status & (USART_SR_FE | USART_SR_NE | USART_SR_PE)) == 0U)) {
            uint16_t next = (uint16_t)((s_rx_head + 1U) %
                                       CBB_UART_RX_BUFFER_SIZE);
            if (next != s_rx_tail) {
                s_rx_buffer[s_rx_head] = value;
                s_rx_head = next;
            }
        }
    }
}
