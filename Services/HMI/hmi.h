#ifndef CBB_HMI_H
#define CBB_HMI_H

#include <stdbool.h>
#include <stdint.h>
#include "../../Application/app_types.h"

bool CBB_HMI_Init(void);
CBB_CommandType CBB_HMI_ReadCommand(uint32_t now_ms, CBB_SystemState state);
bool CBB_HMI_Render(const CBB_SystemSnapshot *snapshot);

#endif
