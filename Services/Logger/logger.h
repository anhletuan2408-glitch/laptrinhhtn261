#ifndef CBB_LOGGER_H
#define CBB_LOGGER_H

#include <stdbool.h>
#include <stdint.h>
#include "../../Application/app_types.h"

bool CBB_Logger_Open(uint32_t start_timestamp_ms);
bool CBB_Logger_Write(const CBB_LogRecord *record);
bool CBB_Logger_Flush(void);
bool CBB_Logger_Close(void);

#endif
