#ifndef CBB_DS3231_H
#define CBB_DS3231_H

#include <stdbool.h>
#include "../../Application/app_types.h"

bool CBB_DS3231_Init(void);
bool CBB_DS3231_Read(CBB_DateTime *datetime);
bool CBB_DS3231_Set(const CBB_DateTime *datetime);

#endif
