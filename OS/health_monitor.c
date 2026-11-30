#include "health_monitor.h"

#include "../Drivers/Watchdog/iwdg_reg.h"

EventGroupHandle_t g_cbb_health_event_group = NULL;

BaseType_t CBB_Health_Init(void)
{
    g_cbb_health_event_group = xEventGroupCreate();
    return (g_cbb_health_event_group != NULL) ? pdPASS : pdFAIL;
}

void CBB_Health_StartWatchdog(void)
{
    CBB_IWDG_Init();
}

void CBB_Health_Mark(EventBits_t task_bit)
{
    if (g_cbb_health_event_group != NULL)
        (void)xEventGroupSetBits(g_cbb_health_event_group, task_bit);
}

bool CBB_Health_CheckAndRefresh(void)
{
    EventBits_t bits;
    if (g_cbb_health_event_group == NULL) return false;
    bits = xEventGroupClearBits(g_cbb_health_event_group, CBB_HEALTH_ALL);
    if ((bits & CBB_HEALTH_ALL) != CBB_HEALTH_ALL) return false;
    CBB_IWDG_Refresh();
    return true;
}
