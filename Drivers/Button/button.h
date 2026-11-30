#ifndef CBB_BUTTON_H
#define CBB_BUTTON_H

#include <stdbool.h>
#include <stdint.h>
#include "../../Application/app_types.h"

void CBB_Button_Init(void);
CBB_CommandType CBB_Button_Poll(uint32_t now_ms, CBB_SystemState state);

#endif
