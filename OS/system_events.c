#include "system_events.h"

EventGroupHandle_t g_cbb_event_group = NULL;

BaseType_t CBB_SystemEvents_Init(void)
{
    g_cbb_event_group = xEventGroupCreate();
    return (g_cbb_event_group != NULL) ? pdPASS : pdFAIL;
}
