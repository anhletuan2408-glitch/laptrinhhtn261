#include "hall.h"

#include "../../Core/board_config.h"
#include "../../Core/reg_gpio.h"

static volatile uint32_t last_cap = 0;
static volatile uint32_t period_us = 0;
static volatile uint32_t pulse_cnt = 0;

void CBB_Hall_Init(void)
{
    uint32_t tim_clk = CBB_APB1_CLOCK_HZ * 2U;

    last_cap = 0;
    period_us = 0;
    pulse_cnt = 0;

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    (void)RCC->APB1ENR;

    // PA5 -> TIM2_CH1 (AF1), pull-up
    CBB_GPIO_Mode(CBB_HALL_GPIO, CBB_HALL_PIN, 2U);
    CBB_GPIO_AF(CBB_HALL_GPIO, CBB_HALL_PIN, 1U);
    CBB_GPIO_Pull(CBB_HALL_GPIO, CBB_HALL_PIN, 1U);

    // TIM2 dem 1 MHz (1 tick = 1 us), Input Capture CH1
    CBB_HALL_TIMER->CR1 = 0U;
    CBB_HALL_TIMER->PSC = (tim_clk / 1000000U) - 1U;
    CBB_HALL_TIMER->ARR = 0xFFFFFFFFUL;
    CBB_HALL_TIMER->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_IC1F_1;
    CBB_HALL_TIMER->CCER = TIM_CCER_CC1E;
    CBB_HALL_TIMER->DIER = TIM_DIER_CC1IE;
    CBB_HALL_TIMER->EGR = TIM_EGR_UG;
    CBB_HALL_TIMER->SR = 0U;
    CBB_HALL_TIMER->CR1 = TIM_CR1_CEN;

    NVIC_SetPriority(TIM2_IRQn, 6U);
    NVIC_EnableIRQ(TIM2_IRQn);
}

void CBB_Hall_IRQHandler(void)
{
    if (CBB_HALL_TIMER->SR & TIM_SR_CC1IF) {
        uint32_t cap = CBB_HALL_TIMER->CCR1;
        if (pulse_cnt > 0U) {
            period_us = cap - last_cap;
        }
        last_cap = cap;
        pulse_cnt++;
        CBB_HALL_TIMER->SR &= ~TIM_SR_CC1IF;
    }
}

float CBB_Hall_GetSpeedKmh(uint32_t now_ms)
{
    uint32_t T, dt;
    (void)now_ms;

    __disable_irq();
    T = period_us;
    dt = CBB_HALL_TIMER->CNT - last_cap;
    __enable_irq();

    // qua 1 giay khong co xung thi coi nhu dung yen
    if (T == 0U || dt > (CBB_HALL_ZERO_TIMEOUT_MS * 1000U)) {
        return 0.0f;
    }

    return (CBB_WHEEL_CIRCUMFERENCE_M * 3600000.0f) /
           ((float)T * (float)CBB_HALL_PULSES_PER_REV);
}

uint32_t CBB_Hall_GetPulseCount(void)
{
    return pulse_cnt;
}

void TIM2_IRQHandler(void)
{
    CBB_Hall_IRQHandler();
}
