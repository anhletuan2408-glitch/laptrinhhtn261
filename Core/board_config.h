#ifndef CBB_BOARD_CONFIG_H
#define CBB_BOARD_CONFIG_H

#include "stm32f411xe.h"

/* Clock 100 MHz (APB1 = 50 MHz, APB2 = 100 MHz) */
#define CBB_APB1_CLOCK_HZ              (SystemCoreClock / 2U)
#define CBB_APB2_CLOCK_HZ              (SystemCoreClock)

/* I2C1: PB8=SCL, PB7=SDA (AF4), 400 kHz - MPU6050 (0x69) & DS3231 (0x68) */
#define CBB_I2C                        I2C1
#define CBB_I2C_GPIO                   GPIOB
#define CBB_I2C_SCL_PIN                8U
#define CBB_I2C_SDA_PIN                7U
#define CBB_I2C_CLOCK_HZ               400000U
#define CBB_MPU6050_ADDR               0x69U
#define CBB_DS3231_ADDR                0x68U
#define CBB_RTC_RETRY_MS               5000U

/* TFT ST7735 1.8" (SPI2) */
#define CBB_TFT_SPI                    SPI2
#define CBB_TFT_SPI_GPIO               GPIOB
#define CBB_TFT_SCK_PIN                13U
#define CBB_TFT_MOSI_PIN               15U
#define CBB_TFT_CS_GPIO                GPIOB
#define CBB_TFT_CS_PIN                 3U
#define CBB_TFT_DC_GPIO                GPIOA
#define CBB_TFT_DC_PIN                 9U
#define CBB_TFT_RST_GPIO               GPIOA
#define CBB_TFT_RST_PIN                10U
#define CBB_TFT_BGR                    1U

/* Hall input: PA5 = TIM2_CH1 (AF1) */
#define CBB_HALL_GPIO                  GPIOA
#define CBB_HALL_PIN                   5U
#define CBB_HALL_TIMER                 TIM2
#define CBB_HALL_PULSES_PER_REV        20U
#define CBB_WHEEL_CIRCUMFERENCE_M      1.884f
#define CBB_HALL_ZERO_TIMEOUT_MS       1000U

/* Speed simulator: PA1 (ADC1_IN1) -> PA6 (TIM3_CH1 PWM) -> PA5 */
#define CBB_SPEED_SIM_ENABLE           1
#define CBB_POT_GPIO                   GPIOA
#define CBB_POT_PIN                    1U
#define CBB_POT_ADC                    ADC1
#define CBB_POT_ADC_CHANNEL            1U
#define CBB_HALL_SIM_GPIO              GPIOA
#define CBB_HALL_SIM_PIN               6U
#define CBB_HALL_SIM_TIMER             TIM3
#define CBB_HALL_SIM_AF                2U
#define CBB_SPEED_SIM_MAX_KMH          180.0f
#define CBB_SPEED_SIM_DEADBAND_KMH     1.5f

/* Buttons: SW1=PB0, SW2=PB1, SW3=PB10 (active low, keo len noi) */
#define CBB_BUTTON_GPIO                GPIOB
#define CBB_BUTTON_START_STOP_PIN      0U
#define CBB_BUTTON_NEXT_PIN            1U
#define CBB_BUTTON_MARK_PIN            10U
#define CBB_BUTTON_DEBOUNCE_MS         30U

/* LED PC13 & Buzzer PA8 */
#define CBB_LED_GPIO                   GPIOC
#define CBB_LED_PIN                    13U
#define CBB_LED_ACTIVE_LOW             1U
#define CBB_BUZZER_GPIO                GPIOA
#define CBB_BUZZER_PIN                 8U

/* USART2 PC logger: PA2=TX, PA3=RX, 115200 */
#define CBB_TELEMETRY_USART            USART2
#define CBB_TELEMETRY_GPIO             GPIOA
#define CBB_TELEMETRY_TX_PIN           2U
#define CBB_TELEMETRY_RX_PIN           3U
#define CBB_TELEMETRY_BAUD             115200U

/* Event detection thresholds */
#define CBB_HARD_BRAKE_X_G            (-0.70f)
#define CBB_CRASH_DELTA_G               2.00f
#define CBB_CRASH_COMBO_DELTA_G         1.50f
#define CBB_CRASH_COMBO_GYRO_DPS      250.00f
#define CBB_ROLLOVER_ANGLE_DEG         55.00f
#define CBB_ROLLOVER_CONFIRM_SAMPLES    3U
#define CBB_EVENT_REARM_MS              500U
#define CBB_ACCEL_X_BIAS_G               0.00f
#define CBB_ACCEL_FILTER_ALPHA           0.35f
#define CBB_HARD_BRAKE_CONFIRM_SAMPLES   2U
#define CBB_OVERSPEED_KMH               80.0f
#define CBB_OVERSPEED_RELEASE_KMH       75.0f
#define CBB_OVERSPEED_CONFIRM_SAMPLES    5U

/* Watchdog */
#define CBB_ENABLE_WATCHDOG              1
#define CBB_HEALTH_CHECK_MS           1000U

#endif
