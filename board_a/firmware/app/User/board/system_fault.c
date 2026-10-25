#include "system_fault.h"

#include "board_pins.h"

#include "stm32f4xx_hal.h"

#define SYSTEM_FAULT_LED_PORT   GPIOE   /* 见 shared/board_pins.h：A 板红灯在 GPIOE（PE11） */
#define SYSTEM_FAULT_LED_PIN    BOARD_LED_PIN_R   /* 红灯：失败专用 */

/* 粗延时循环次数：只为了让闪烁肉眼可辨，不追求精度。
 * 刻意不依赖 HAL_GetTick()——HAL 时基可能正是挂掉的原因。
 * 约 4M 次空转 ≈ 0.15s（168MHz、-O3、volatile 计数）。 */
#define SYSTEM_FAULT_DELAY_LOOPS  4000000u

static SystemBootStage_e s_boot_stage = SYSTEM_STAGE_HAL;

static void SystemFault_LedWrite(uint8_t on)
{
#if (BOARD_LED_ACTIVE_HIGH != 0u)
    HAL_GPIO_WritePin(SYSTEM_FAULT_LED_PORT, SYSTEM_FAULT_LED_PIN,
                      (on != 0u) ? GPIO_PIN_SET : GPIO_PIN_RESET);
#else
    HAL_GPIO_WritePin(SYSTEM_FAULT_LED_PORT, SYSTEM_FAULT_LED_PIN,
                      (on != 0u) ? GPIO_PIN_RESET : GPIO_PIN_SET);
#endif
}

static void SystemFault_Delay(void)
{
    volatile uint32_t i;

    for (i = 0u; i < SYSTEM_FAULT_DELAY_LOOPS; ++i)
    {
    }
}

/* 闪 count 次，然后长停；由调用方决定是否循环 */
static void SystemFault_BlinkGroup(uint32_t count)
{
    uint32_t i;

    SystemFault_LedWrite(0u);
    for (i = 0u; i < count; ++i)
    {
        SystemFault_LedWrite(1u);
        SystemFault_Delay();
        SystemFault_LedWrite(0u);
        SystemFault_Delay();
    }
    SystemFault_Delay();
    SystemFault_Delay();
}

void SystemFault_SetStage(SystemBootStage_e stage)
{
    s_boot_stage = stage;
}

void SystemFault_ReportBootFault(void)
{
    for (;;)
    {
        SystemFault_BlinkGroup((uint32_t)s_boot_stage);
    }
}
