#ifndef CBB_UART_REG_H
#define CBB_UART_REG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void CBB_UART_Init(void);
bool CBB_UART_Write(const char *data, size_t length);
bool CBB_UART_ReadByte(uint8_t *value);

#endif
