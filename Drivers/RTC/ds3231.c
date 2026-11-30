#include "ds3231.h"

#include <stddef.h>
#include "../Bus/i2c_reg.h"
#include "../../Core/board_config.h"

#define REG_TIME     0x00U
#define REG_CONTROL  0x0EU
#define REG_STATUS   0x0FU
#define BIT_OSF      0x80U

static bool bcd_valid(uint8_t b)
{
    return ((b >> 4) <= 9U) && ((b & 0x0FU) <= 9U);
}

static uint8_t bcd2dec(uint8_t b)
{
    return (uint8_t)(((b >> 4) * 10U) + (b & 0x0FU));
}

static uint8_t dec2bcd(uint8_t d)
{
    return (uint8_t)(((d / 10U) << 4) | (d % 10U));
}

static uint8_t days_in_month(uint16_t year, uint8_t month)
{
    static const uint8_t days[12] = {
        31U, 28U, 31U, 30U, 31U, 30U, 31U, 31U, 30U, 31U, 30U, 31U
    };
    bool leap;
    if (month < 1U || month > 12U) return 0U;
    if (month == 2U) {
        leap = ((year % 4U) == 0U) &&
               (((year % 100U) != 0U) || ((year % 400U) == 0U));
        return leap ? 29U : 28U;
    }
    return days[month - 1U];
}

static bool datetime_valid(const CBB_DateTime *dt)
{
    if (dt->year < 2000U || dt->year > 2099U ||
        dt->month < 1U || dt->month > 12U) {
        return false;
    }
    return (dt->day >= 1U && dt->day <= days_in_month(dt->year, dt->month)) &&
           (dt->hour <= 23U && dt->minute <= 59U && dt->second <= 59U);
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
    uint8_t sec_b, min_b, hr_b, day_b, mon_b, yr_b;
    bool bcd_ok, hr_ok = true;

    if (datetime == NULL) return false;
    if (!CBB_I2C_ReadReg(CBB_DS3231_ADDR, REG_STATUS, &stat, 1U)) return false;
    if (!CBB_I2C_ReadReg(CBB_DS3231_ADDR, REG_TIME, buf, 7U)) return false;

    sec_b = buf[0] & 0x7FU;
    min_b = buf[1] & 0x7FU;
    hr_b  = ((buf[2] & 0x40U) != 0U) ? (buf[2] & 0x1FU) : (buf[2] & 0x3FU);
    day_b = buf[4] & 0x3FU;
    mon_b = buf[5] & 0x1FU;
    yr_b  = buf[6];
    bcd_ok = bcd_valid(sec_b) && bcd_valid(min_b) && bcd_valid(hr_b) &&
             bcd_valid(day_b) && bcd_valid(mon_b) && bcd_valid(yr_b);

    datetime->second = bcd2dec(sec_b);
    datetime->minute = bcd2dec(min_b);
    if ((buf[2] & 0x40U) != 0U) {
        /* che do 12h: bit 5 la PM */
        uint8_t h12 = bcd2dec(hr_b);
        if (h12 < 1U || h12 > 12U) {
            hr_ok = false;
            datetime->hour = 0U;
        } else {
            datetime->hour = (uint8_t)((h12 % 12U) +
                                       (((buf[2] & 0x20U) != 0U) ? 12U : 0U));
        }
    } else {
        datetime->hour = bcd2dec(hr_b);
    }
    datetime->day   = bcd2dec(day_b);
    datetime->month = bcd2dec(mon_b);
    datetime->year  = (uint16_t)(2000U + bcd2dec(yr_b));

    datetime->valid = ((stat & BIT_OSF) == 0U) && bcd_ok && hr_ok &&
                      datetime_valid(datetime);
    return true;
}

bool CBB_DS3231_Set(const CBB_DateTime *datetime)
{
    uint8_t buf[7];
    uint8_t stat = 0;

    if (datetime == NULL || !datetime_valid(datetime)) {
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
