#include "watchdog.h"

static uint8_t g_wdog_reset_flag = 0;

void watchdog_init(uint32_t timeout_ms)
{
    if (RCC_GetFlagStatus(RCC_FLAG_IWDGRST) != RESET) {
        g_wdog_reset_flag = 1;
        RCC_ClearFlag();
    }

    RCC_LSICmd(ENABLE);
    while (RCC_GetFlagStatus(RCC_FLAG_LSIRDY) == RESET);

    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_32);
    /* LSI≈40kHz / 32 = ~1250Hz. Reload = timeout_ms * 1.25 */
    IWDG_SetReload((uint16_t)(((uint32_t)timeout_ms * 125) / 100));
    IWDG_ReloadCounter();
    IWDG_Enable();
}

void watchdog_feed(void)
{
    IWDG_ReloadCounter();
}

uint8_t watchdog_did_reset(void)
{
    return g_wdog_reset_flag;
}
