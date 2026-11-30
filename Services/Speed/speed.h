#ifndef CBB_SPEED_H
#define CBB_SPEED_H

#include <stdint.h>

void CBB_Speed_Init(void);
float CBB_Speed_GetKmh(uint32_t now_ms);

#endif
