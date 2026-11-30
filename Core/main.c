#include "stm32f411xe.h"
#include "clock.h"
#include "../OS/os_init.h"

int main(void)
{
    NVIC_SetPriorityGrouping(3U);
    if (!CBB_Clock_Init100MHz() || !CBB_OS_Init()) {
        for (;;) { }
    }
    CBB_OS_Start();
    return 0;
}
