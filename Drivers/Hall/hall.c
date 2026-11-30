#include "hall.h"

#include "../../Core/board_config.h"
#include "../../Core/reg_gpio.h"

static volatile uint32_t last_cap = 0;
static volatile uint32_t period_us = 0;
static volatile uint32_t pulse_cnt = 0;
static volatile bool timed_out = true;

void CBB_Hall_Init(void)
{
    uint32_t tim_clk = CBB_APB1_CLOCK_HZ * 2U;

    last_cap = 0;
    period_us = 0;
    pulse_cnt = 0;
    timed_out = true;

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
    uint32_t sr = CBB_HALL_TIMER->SR;
    if ((sr & TIM_SR_CC1OF) != 0U) {
        CBB_HALL_TIMER->SR = ~TIM_SR_CC1OF;
    }
    if ((sr & TIM_SR_CC1IF) != 0U) {
        uint32_t cap = CBB_HALL_TIMER->CCR1; /* doc CCR1 tu dong xoa CC1IF */
        if (!timed_out && (pulse_cnt > 0U)) {
            uint32_t diff = cap - last_cap;
            if (diff < 500U) {
                return; /* bo qua xung nhieu < 500 us */
            }
            period_us = diff;
        }
        last_cap = cap;
        timed_out = false;
        pulse_cnt++;
    }
}

float CBB_Hall_GetSpeedKmh(uint32_t now_ms)
{
    uint32_t T, dt, primask;
    (void)now_ms;

    primask = __get_PRIMASK();
    __disable_irq();
    T = period_us;
    dt = CBB_HALL_TIMER->CNT - last_cap;
    if (dt > (CBB_HALL_ZERO_TIMEOUT_MS * 1000U)) {
        period_us = 0U;
        timed_out = true;
        T = 0U;
    }
    if (primask == 0U) __enable_irq();

    if (T == 0U) {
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
