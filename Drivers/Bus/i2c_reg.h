#ifndef CBB_I2C_REG_H
#define CBB_I2C_REG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

bool CBB_I2C_Init(void);
bool CBB_I2C_Write(uint8_t address_7bit, const uint8_t *data, size_t length);
bool CBB_I2C_WriteReg(uint8_t address_7bit, uint8_t reg,
                      const uint8_t *data, size_t length);
bool CBB_I2C_ReadReg(uint8_t address_7bit, uint8_t reg,
                     uint8_t *data, size_t length);

#endif
