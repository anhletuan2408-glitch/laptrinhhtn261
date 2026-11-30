#include "ds3231.h"

#include <stddef.h>
#include "../Bus/i2c_reg.h"
#include "../../Core/board_config.h"

#define REG_TIME     0x00U
#define REG_CONTROL  0x0EU
#define REG_STATUS   0x0FU
#define BIT_OSF      0x80U

static uint8_t bcd2dec(uint8_t b)
{
    return (uint8_t)(((b >> 4) * 10U) + (b & 0x0FU));
}

static uint8_t dec2bcd(uint8_t d)
{
    return (uint8_t)(((d / 10U) << 4) | (d % 10U));
}

bool CBB_DS3231_Init(void)
{
    uint8_t ctrl = 0;
    if (!CBB_I2C_ReadReg(CBB_DS3231_ADDR, REG_CONTROL, &ctrl, 1U)) {
        return false;
    }
    ctrl &= (uint8_t)~0x80U; // bat dao dong (EOSC = 0)
    return CBB_I2C_WriteReg(CBB_DS3231_ADDR, REG_CONTROL, &ctrl, 1U);
}

bool CBB_DS3231_Read(CBB_DateTime *datetime)
{
    uint8_t buf[7];
    uint8_t stat = 0;

    if (datetime == NULL) return false;
    if (!CBB_I2C_ReadReg(CBB_DS3231_ADDR, REG_STATUS, &stat, 1U)) return false;
    if (!CBB_I2C_ReadReg(CBB_DS3231_ADDR, REG_TIME, buf, 7U)) return false;

    datetime->second = bcd2dec(buf[0] & 0x7FU);
    datetime->minute = bcd2dec(buf[1] & 0x7FU);
    datetime->hour   = bcd2dec(buf[2] & 0x3FU); // che do 24h
    datetime->day    = bcd2dec(buf[4] & 0x3FU);
    datetime->month  = bcd2dec(buf[5] & 0x1FU);
    datetime->year   = (uint16_t)(2000U + bcd2dec(buf[6]));

    datetime->valid = ((stat & BIT_OSF) == 0U) &&
                      (datetime->month >= 1U && datetime->month <= 12U) &&
                      (datetime->day >= 1U && datetime->day <= 31U) &&
                      (datetime->hour <= 23U && datetime->minute <= 59U && datetime->second <= 59U);
    return true;
}

bool CBB_DS3231_Set(const CBB_DateTime *datetime)
{
    uint8_t buf[7];
    uint8_t stat = 0;

    if (datetime == NULL) return false;
    if (datetime->year < 2000U || datetime->year > 2099U ||
        datetime->month < 1U || datetime->month > 12U ||
        datetime->day < 1U || datetime->day > 31U ||
        datetime->hour > 23U || datetime->minute > 59U || datetime->second > 59U) {
        return false;
    }

    buf[0] = dec2bcd(datetime->second);
    buf[1] = dec2bcd(datetime->minute);
    buf[2] = dec2bcd(datetime->hour);
    buf[3] = 1U;
    buf[4] = dec2bcd(datetime->day);
    buf[5] = dec2bcd(datetime->month);
    buf[6] = dec2bcd((uint8_t)(datetime->year - 2000U));

    if (!CBB_I2C_WriteReg(CBB_DS3231_ADDR, REG_TIME, buf, 7U)) return false;
    if (!CBB_I2C_ReadReg(CBB_DS3231_ADDR, REG_STATUS, &stat, 1U)) return false;
    stat &= (uint8_t)~BIT_OSF; // xoa co OSF sau khi set gio
    return CBB_I2C_WriteReg(CBB_DS3231_ADDR, REG_STATUS, &stat, 1U);
}
