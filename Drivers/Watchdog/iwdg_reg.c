#include "iwdg_reg.h"

#include "../../Core/board_config.h"

void CBB_IWDG_Init(void)
{
#if CBB_ENABLE_WATCHDOG
    /* Freeze IWDG while a debugger halts the core. */
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;
    IWDG->KR = 0x5555U;
    IWDG->PR = 6U;       /* LSI / 256. */
    IWDG->RLR = 999U;    /* About 8 s for a nominal 32 kHz LSI. */
    while (IWDG->SR != 0U) { }
    IWDG->KR = 0xAAAAU;
    IWDG->KR = 0xCCCCU;
#endif
}

void CBB_IWDG_Refresh(void)
{
#if CBB_ENABLE_WATCHDOG
    IWDG->KR = 0xAAAAU;
#endif
}
