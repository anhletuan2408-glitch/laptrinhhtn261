#include "clock.h"
#include "../OS/os_init.h"

int main(void)
{
    if (!CBB_Clock_Init100MHz() || !CBB_OS_Init()) {
        for (;;) { }
    }
    CBB_OS_Start();
    return 0;
}
