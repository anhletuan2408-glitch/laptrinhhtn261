#include "st7735.h"

#include <stddef.h>
#include "../../Core/board_config.h"
#include "../../Core/reg_gpio.h"

#define ST7735_SWRESET 0x01U
#define ST7735_SLPOUT  0x11U
#define ST7735_COLMOD  0x3AU
#define ST7735_MADCTL  0x36U
#define ST7735_CASET   0x2AU
#define ST7735_RASET   0x2BU
#define ST7735_RAMWR   0x2CU
#define ST7735_DISPON  0x29U
#define ST7735_INVON   0x21U

static const uint8_t s_digits[10][5] = {
    {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},
    {0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},
    {0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E}
};

static const uint8_t s_letters[26][5] = {
    {0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},
    {0x3E,0x41,0x41,0x41,0x22},{0x7F,0x41,0x41,0x22,0x1C},
    {0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},
    {0x3E,0x41,0x49,0x49,0x7A},{0x7F,0x08,0x08,0x08,0x7F},
    {0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},
    {0x7F,0x08,0x14,0x22,0x41},{0x7F,0x40,0x40,0x40,0x40},
    {0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},
    {0x3E,0x41,0x41,0x41,0x3E},{0x7F,0x09,0x09,0x09,0x06},
    {0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},
    {0x46,0x49,0x49,0x49,0x31},{0x01,0x01,0x7F,0x01,0x01},
    {0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},
    {0x3F,0x40,0x38,0x40,0x3F},{0x63,0x14,0x08,0x14,0x63},
    {0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43}
};

static void delay_ms(uint32_t milliseconds)
{
    volatile uint32_t count = (SystemCoreClock / 8000U) * milliseconds;
    while (count-- != 0U) __NOP();
}

static uint8_t transfer(uint8_t value)
{
    while ((CBB_TFT_SPI->SR & SPI_SR_TXE) == 0U) { }
    *(__IO uint8_t *)&CBB_TFT_SPI->DR = value;
    while ((CBB_TFT_SPI->SR & SPI_SR_RXNE) == 0U) { }
    return *(__IO uint8_t *)&CBB_TFT_SPI->DR;
}

static void select(bool selected)
{
    CBB_GPIO_Write(CBB_TFT_CS_GPIO, CBB_TFT_CS_PIN, !selected);
}

static void command(uint8_t value)
{
    CBB_GPIO_Write(CBB_TFT_DC_GPIO, CBB_TFT_DC_PIN, false);
    select(true);
    (void)transfer(value);
    select(false);
}

static void data8(uint8_t value)
{
    CBB_GPIO_Write(CBB_TFT_DC_GPIO, CBB_TFT_DC_PIN, true);
    select(true);
    (void)transfer(value);
    select(false);
}

static void set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    command(ST7735_CASET);
    CBB_GPIO_Write(CBB_TFT_DC_GPIO, CBB_TFT_DC_PIN, true);
    select(true);
    (void)transfer((uint8_t)(x0 >> 8U)); (void)transfer((uint8_t)x0);
    (void)transfer((uint8_t)(x1 >> 8U)); (void)transfer((uint8_t)x1);
    select(false);
    command(ST7735_RASET);
    CBB_GPIO_Write(CBB_TFT_DC_GPIO, CBB_TFT_DC_PIN, true);
    select(true);
    (void)transfer((uint8_t)(y0 >> 8U)); (void)transfer((uint8_t)y0);
    (void)transfer((uint8_t)(y1 >> 8U)); (void)transfer((uint8_t)y1);
    select(false);
    command(ST7735_RAMWR);
}

static const uint8_t *glyph(char c)
{
    static const uint8_t blank[5] = {0,0,0,0,0};
    static const uint8_t dash[5] = {0x08,0x08,0x08,0x08,0x08};
    static const uint8_t dot[5] = {0,0x60,0x60,0,0};
    static const uint8_t colon[5] = {0,0x36,0x36,0,0};
    static const uint8_t exclamation[5] = {0,0,0x5F,0,0};
    if ((c >= 'a') && (c <= 'z')) c = (char)(c - ('a' - 'A'));
    if ((c >= '0') && (c <= '9')) return s_digits[c - '0'];
    if ((c >= 'A') && (c <= 'Z')) return s_letters[c - 'A'];
    if (c == '-') return dash;
    if (c == '.') return dot;
    if (c == ':') return colon;
    if (c == '!') return exclamation;
    return blank;
}

static void gpio_speed(GPIO_TypeDef *gpio, uint32_t pin, uint32_t speed)
{
    gpio->OSPEEDR = (gpio->OSPEEDR & ~(3UL << (pin * 2U))) |
                    ((speed & 3UL) << (pin * 2U));
}

bool CBB_ST7735_Init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_SPI2EN;
    (void)RCC->APB1ENR;
    /* Dat toc do High cho SPI2 12.5 MHz va cac chan dieu khien TFT */
    gpio_speed(CBB_TFT_SPI_GPIO, CBB_TFT_SCK_PIN, 2U);
    gpio_speed(CBB_TFT_SPI_GPIO, CBB_TFT_MOSI_PIN, 2U);
    gpio_speed(CBB_TFT_CS_GPIO, CBB_TFT_CS_PIN, 2U);
    gpio_speed(CBB_TFT_DC_GPIO, CBB_TFT_DC_PIN, 2U);
    gpio_speed(CBB_TFT_RST_GPIO, CBB_TFT_RST_PIN, 2U);
    CBB_GPIO_Mode(CBB_TFT_SPI_GPIO, CBB_TFT_SCK_PIN, 2U);
    CBB_GPIO_Mode(CBB_TFT_SPI_GPIO, CBB_TFT_MOSI_PIN, 2U);
    CBB_GPIO_AF(CBB_TFT_SPI_GPIO, CBB_TFT_SCK_PIN, 5U);
    CBB_GPIO_AF(CBB_TFT_SPI_GPIO, CBB_TFT_MOSI_PIN, 5U);
    /* Keo CS len cao truoc khi bat output de tranh xung thap luc khoi dong */
    select(false);
    CBB_GPIO_Mode(CBB_TFT_CS_GPIO, CBB_TFT_CS_PIN, 1U);
    CBB_GPIO_Mode(CBB_TFT_DC_GPIO, CBB_TFT_DC_PIN, 1U);
    CBB_GPIO_Mode(CBB_TFT_RST_GPIO, CBB_TFT_RST_PIN, 1U);

    CBB_TFT_SPI->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI |
                       SPI_CR1_BR_0;
    CBB_TFT_SPI->CR1 |= SPI_CR1_SPE;

    CBB_GPIO_Write(CBB_TFT_RST_GPIO, CBB_TFT_RST_PIN, false);
    delay_ms(20U);
    CBB_GPIO_Write(CBB_TFT_RST_GPIO, CBB_TFT_RST_PIN, true);
    delay_ms(120U);
    command(ST7735_SWRESET); delay_ms(150U);
    command(ST7735_SLPOUT);  delay_ms(150U);
    command(ST7735_COLMOD); data8(0x05U);
    command(ST7735_MADCTL); data8(CBB_TFT_BGR ? 0xA8U : 0xA0U);
    command(ST7735_INVON);
    command(ST7735_DISPON); delay_ms(100U);
    CBB_ST7735_Fill(CBB_COLOR_BLACK);
    return true;
}

void CBB_ST7735_FillRect(uint16_t x, uint16_t y, uint16_t width,
                        uint16_t height, uint16_t color)
{
    uint32_t pixels;
    if ((x >= CBB_TFT_WIDTH) || (y >= CBB_TFT_HEIGHT) ||
        (width == 0U) || (height == 0U)) return;
    if ((x + width) > CBB_TFT_WIDTH) width = CBB_TFT_WIDTH - x;
    if ((y + height) > CBB_TFT_HEIGHT) height = CBB_TFT_HEIGHT - y;
    set_window(x, y, (uint16_t)(x + width - 1U),
               (uint16_t)(y + height - 1U));
    CBB_GPIO_Write(CBB_TFT_DC_GPIO, CBB_TFT_DC_PIN, true);
    select(true);
    pixels = (uint32_t)width * height;
    while (pixels-- != 0U) {
        (void)transfer((uint8_t)(color >> 8U));
        (void)transfer((uint8_t)color);
    }
    select(false);
}

void CBB_ST7735_Fill(uint16_t color)
{
    CBB_ST7735_FillRect(0U, 0U, CBB_TFT_WIDTH, CBB_TFT_HEIGHT, color);
}

void CBB_ST7735_DrawText(uint16_t x, uint16_t y, const char *text,
                        uint16_t foreground, uint16_t background,
                        uint8_t scale)
{
    uint8_t column, row, sx, sy;
    if ((text == NULL) || (scale == 0U)) return;
    while ((*text != '\0') && ((x + (6U * scale)) <= CBB_TFT_WIDTH)) {
        const uint8_t *shape = glyph(*text++);
        if ((y + (8U * scale)) > CBB_TFT_HEIGHT) return;
        set_window(x, y, (uint16_t)(x + 6U * scale - 1U),
                   (uint16_t)(y + 8U * scale - 1U));
        CBB_GPIO_Write(CBB_TFT_DC_GPIO, CBB_TFT_DC_PIN, true);
        select(true);
        for (row = 0U; row < 8U; ++row) {
            for (sy = 0U; sy < scale; ++sy) {
                for (column = 0U; column < 6U; ++column) {
                    uint16_t color = ((column < 5U) &&
                        ((shape[column] & (1U << row)) != 0U)) ?
                        foreground : background;
                    for (sx = 0U; sx < scale; ++sx) {
                        (void)transfer((uint8_t)(color >> 8U));
                        (void)transfer((uint8_t)color);
                    }
                }
            }
        }
        select(false);
        x = (uint16_t)(x + 6U * scale);
    }
}
