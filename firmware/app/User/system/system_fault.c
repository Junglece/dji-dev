/* 系统启动阶段故障的分组红灯指示。 */
#include "system_fault.h"

#include "board_gpio.h"

/* 故障灯使用粗延时，不依赖可能已失效的HAL时基；仅用于肉眼区分闪烁分组。 */
#define SYSTEM_FAULT_DELAY_LOOPS  4000000u

static SystemBootStage_e s_boot_stage = SYSTEM_STAGE_HAL;


/* 执行不依赖系统时基的粗延时。 */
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

    BoardGpio_WriteActive(BOARD_GPIO_LED_RED, 0);
    for (i = 0u; i < count; ++i)
    {
        BoardGpio_WriteActive(BOARD_GPIO_LED_RED, 1);
        SystemFault_Delay();
        BoardGpio_WriteActive(BOARD_GPIO_LED_RED, 0);
        SystemFault_Delay();
    }
    SystemFault_Delay();
    SystemFault_Delay();
}

/* 记录启动阶段，供Error_Handler显示分组灯效。 */
void SystemFault_SetStage(SystemBootStage_e stage)
{
    s_boot_stage = stage;
}

/* 持续闪烁当前启动阶段码，不返回。 */
void SystemFault_ReportBootFault(void)
{
    for (;;)
    {
        SystemFault_BlinkGroup((uint32_t)s_boot_stage);
    }
}
