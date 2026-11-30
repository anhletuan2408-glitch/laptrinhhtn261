#include "speed_sim.h"

#include "../../Core/board_config.h"
#include "../../Core/reg_gpio.h"

#define SIM_TIM_HZ 100000UL

static bool sim_ready = false;

static uint16_t adc_read_one(void)
{
    uint32_t t;
    CBB_POT_ADC->SQR3 = CBB_POT_ADC_CHANNEL;
    CBB_POT_ADC->SR = 0U;
    CBB_POT_ADC->CR2 |= ADC_CR2_SWSTART;
    for (t = 0; t < 10000U; t++) {
        if (CBB_POT_ADC->SR & ADC_SR_EOC) {
            return (uint16_t)(CBB_POT_ADC->DR & 0x0FFFU);
        }
    }
    return 0U;
}

void CBB_SpeedSim_Init(void)
{
#if CBB_SPEED_SIM_ENABLE
    uint32_t tim_clk = CBB_APB1_CLOCK_HZ * 2U;

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    (void)RCC->APB2ENR;

    // PA1: analog doc bien tro RV1
    CBB_GPIO_Mode(CBB_POT_GPIO, CBB_POT_PIN, 3U);
    CBB_GPIO_Pull(CBB_POT_GPIO, CBB_POT_PIN, 0U);

    // ADC1: prescaler /4, 480 cycles
    ADC->CCR = (ADC->CCR & ~ADC_CCR_ADCPRE) | ADC_CCR_ADCPRE_0;
    CBB_POT_ADC->CR1 = 0U;
    CBB_POT_ADC->CR2 = 0U;
    CBB_POT_ADC->SQR1 = 0U;
    CBB_POT_ADC->SQR3 = CBB_POT_ADC_CHANNEL;
    CBB_POT_ADC->SMPR2 = (CBB_POT_ADC->SMPR2 & ~(7UL << (CBB_POT_ADC_CHANNEL * 3U))) |
                         (7UL << (CBB_POT_ADC_CHANNEL * 3U));
    CBB_POT_ADC->CR2 = ADC_CR2_ADON;
    {
        /* cho ADC on dinh (~5-10 us, > t_STAB 3 us) */
        volatile uint32_t stab = 200U;
        while (stab-- != 0U) __NOP();
    }

    // PA6: TIM3_CH1 PWM (AF2), noi jumper J7 sang PA5
    CBB_GPIO_Mode(CBB_HALL_SIM_GPIO, CBB_HALL_SIM_PIN, 2U);
    CBB_GPIO_AF(CBB_HALL_SIM_GPIO, CBB_HALL_SIM_PIN, CBB_HALL_SIM_AF);
    CBB_GPIO_Pull(CBB_HALL_SIM_GPIO, CBB_HALL_SIM_PIN, 0U);

    CBB_HALL_SIM_TIMER->CR1 = 0U;
    CBB_HALL_SIM_TIMER->PSC = (uint16_t)((tim_clk / SIM_TIM_HZ) - 1UL);
    CBB_HALL_SIM_TIMER->ARR = 9999U;
    CBB_HALL_SIM_TIMER->CCR1 = 0U;
    CBB_HALL_SIM_TIMER->CCMR1 = (CBB_HALL_SIM_TIMER->CCMR1 & 0xFF00U) |
                                TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE;
    CBB_HALL_SIM_TIMER->CCER |= TIM_CCER_CC1E;
    CBB_HALL_SIM_TIMER->EGR = TIM_EGR_UG;
    CBB_HALL_SIM_TIMER->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;

    sim_ready = true;
    CBB_SpeedSim_Update();
#endif
}

uint16_t CBB_SpeedSim_ReadPotRaw(void)
{
#if CBB_SPEED_SIM_ENABLE
    uint32_t sum = 0;
    int i;
    if (!sim_ready) return 0U;
    for (i = 0; i < 4; i++) {
        sum += adc_read_one();
    }
    return (uint16_t)(sum / 4U);
#else
    return 0U;
#endif
}

void CBB_SpeedSim_Update(void)
{
#if CBB_SPEED_SIM_ENABLE
    uint16_t raw;
    float kmh, freq;
    uint32_t arr;

    if (!sim_ready) return;

    raw = CBB_SpeedSim_ReadPotRaw();
    kmh = ((float)raw / 4095.0f) * CBB_SPEED_SIM_MAX_KMH;
    if (kmh < CBB_SPEED_SIM_DEADBAND_KMH) {
        CBB_HALL_SIM_TIMER->CCR1 = 0U;
        return;
    }

    freq = (kmh * (float)CBB_HALL_PULSES_PER_REV) / (CBB_WHEEL_CIRCUMFERENCE_M * 3.6f);
    if (freq < 1.6f) {
        CBB_HALL_SIM_TIMER->CCR1 = 0U;
        return;
    }

    arr = (uint32_t)((float)SIM_TIM_HZ / freq);
    if (arr < 20UL) arr = 20UL;
    if (arr > 65535UL) arr = 65535UL;

    CBB_HALL_SIM_TIMER->ARR = (uint16_t)(arr - 1UL);
    CBB_HALL_SIM_TIMER->CCR1 = (uint16_t)(arr / 2U); // duty 50%
#endif
}
