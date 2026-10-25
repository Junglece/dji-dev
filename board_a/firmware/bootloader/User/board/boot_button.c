#include "boot_button.h"

#include "board_pins.h"

#include "stm32f4xx_hal.h"

#define BOOT_BUTTON_PORT GPIOB            /* A 板按键 PB2 */
#define BOOT_BUTTON_PIN  BOARD_KEY_PIN

int BootButton_IsPressedRaw(void)
{
#if (BOARD_KEY_ACTIVE_HIGH != 0u)
    return (HAL_GPIO_ReadPin(BOOT_BUTTON_PORT, BOOT_BUTTON_PIN) == GPIO_PIN_SET) ? 1 : 0;
#else
    return (HAL_GPIO_ReadPin(BOOT_BUTTON_PORT, BOOT_BUTTON_PIN) == GPIO_PIN_RESET) ? 1 : 0;
#endif
}

int BootButton_IsPressedDebounced(uint32_t sample_ms)
{
    uint32_t start = HAL_GetTick();

    if (BootButton_IsPressedRaw() == 0)
    {
        return 0;
    }
    while ((HAL_GetTick() - start) < sample_ms)
    {
        if (BootButton_IsPressedRaw() == 0)
        {
            return 0;   /* 抖动：未稳定按住 */
        }
    }
    return 1;
}

int BootButton_ForceEntryRequested(void)
{
    uint32_t start;

    if (BootButton_IsPressedDebounced(BOOT_BUTTON_DEBOUNCE_MS) == 0)
    {
        return 0;       /* 未按：不等待长按门限 */
    }
    start = HAL_GetTick();
    while ((HAL_GetTick() - start) < BOOT_BUTTON_FORCE_HOLD_MS)
    {
        if (BootButton_IsPressedRaw() == 0)
        {
            return 0;   /* 中途松开：按普通启动继续 */
        }
    }
    return 1;
}
