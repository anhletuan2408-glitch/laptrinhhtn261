#ifndef CBB_EVENT_DETECTION_H
#define CBB_EVENT_DETECTION_H

#include <stdbool.h>
#include "../../Application/app_types.h"

void CBB_EventDetection_Reset(void);
bool CBB_EventDetection_Evaluate(const CBB_SensorSample *sample,
                                 CBB_DetectedEvent *event);

#endif
