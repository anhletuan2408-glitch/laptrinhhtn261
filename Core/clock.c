#include "clock.h"
#include "stm32f411xe.h"

bool CBB_Clock_Init100MHz(void)
{
    uint32_t timeout = 1000000U;
    RCC->CR |= RCC_CR_HSION;
    while (((RCC->CR & RCC_CR_HSIRDY) == 0U) && (--timeout != 0U)) { }
    if (timeout == 0U) return false;

    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;
    PWR->CR |= PWR_CR_VOS;
    (void)PWR->CR;
    FLASH->ACR = FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_PRFTEN |
                 FLASH_ACR_LATENCY_3WS;
    RCC->CFGR = RCC_CFGR_PPRE1_DIV2;
    RCC->PLLCFGR = (16U << RCC_PLLCFGR_PLLM_Pos) |
                   (200U << RCC_PLLCFGR_PLLN_Pos) |
                   (0U << RCC_PLLCFGR_PLLP_Pos) |
                   (4U << RCC_PLLCFGR_PLLQ_Pos);
    RCC->CR |= RCC_CR_PLLON;
    timeout = 1000000U;
    while (((RCC->CR & RCC_CR_PLLRDY) == 0U) && (--timeout != 0U)) { }
    if (timeout == 0U) return false;
    /* Scale 1 chi co hieu luc sau khi bat PLL (RM0383) */
    timeout = 1000000U;
    while (((PWR->CSR & PWR_CSR_VOSRDY) == 0U) && (--timeout != 0U)) { }
    if (timeout == 0U) return false;
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    timeout = 1000000U;
    while (((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) &&
           (--timeout != 0U)) { }
    if (timeout == 0U) return false;
    SystemCoreClockUpdate();
    return SystemCoreClock == 100000000U;
}
