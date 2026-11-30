#include "iwdg_reg.h"

#include "../../Core/board_config.h"

void CBB_IWDG_Init(void)
{
#if CBB_ENABLE_WATCHDOG
    uint32_t timeout = 1000000U;

    /* Dung IWDG khi debugger halt CPU */
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;
    IWDG->KR = 0xCCCCU;  /* bat IWDG va tu dong bat LSI truoc khi sync SR */
    IWDG->KR = 0x5555U;
    IWDG->PR = 6U;       /* LSI / 256 */
    IWDG->RLR = 999U;    /* ~8s voi LSI 32 kHz */
    while ((IWDG->SR != 0U) && (--timeout != 0U)) { }
    IWDG->KR = 0xAAAAU;
#endif
}

void CBB_IWDG_Refresh(void)
{
#if CBB_ENABLE_WATCHDOG
    IWDG->KR = 0xAAAAU;
#endif
}
