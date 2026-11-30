#ifndef CBB_ST7735_H
#define CBB_ST7735_H

#include <stdbool.h>
#include <stdint.h>

#define CBB_TFT_WIDTH   160U
#define CBB_TFT_HEIGHT  128U

#define CBB_COLOR_BLACK   0x0000U
#define CBB_COLOR_WHITE   0xFFFFU
#define CBB_COLOR_RED     0xF800U
#define CBB_COLOR_GREEN   0x07E0U
#define CBB_COLOR_BLUE    0x001FU
#define CBB_COLOR_YELLOW  0xFFE0U
#define CBB_COLOR_CYAN    0x07FFU
#define CBB_COLOR_GRAY    0x8410U

bool CBB_ST7735_Init(void);
void CBB_ST7735_Fill(uint16_t color);
void CBB_ST7735_FillRect(uint16_t x, uint16_t y, uint16_t width,
                        uint16_t height, uint16_t color);
void CBB_ST7735_DrawText(uint16_t x, uint16_t y, const char *text,
                        uint16_t foreground, uint16_t background,
                        uint8_t scale);

#endif
