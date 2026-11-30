#include "alarm.h"
#include "../../Core/board_config.h"
#include "../../Core/reg_gpio.h"

void CBB_Alarm_Init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOCEN;
    (void)RCC->AHB1ENR;
    /* Tat LED/coi truoc khi chuyen sang output de tranh nhay LED luc khoi dong */
    CBB_Alarm_Set(false);
    CBB_GPIO_Mode(CBB_LED_GPIO, CBB_LED_PIN, 1U);
    CBB_GPIO_Mode(CBB_BUZZER_GPIO, CBB_BUZZER_PIN, 1U);
}

void CBB_Alarm_Set(bool enabled)
{
    CBB_GPIO_Write(CBB_LED_GPIO, CBB_LED_PIN,
                   CBB_LED_ACTIVE_LOW ? !enabled : enabled);
    CBB_GPIO_Write(CBB_BUZZER_GPIO, CBB_BUZZER_PIN, enabled);
}
