#include "boot_jump.h"

#include "stm32f4xx_hal.h"

typedef void (*BootJumpEntry_t)(void);

void BootJump_Cleanup(void)
{
    uint32_t i;

    __disable_irq();
    HAL_SuspendTick();
    HAL_DeInit();
    HAL_RCC_DeInit();

    for (i = 0u; i < 8u; ++i)
    {
        NVIC->ICER[i] = 0xFFFFFFFFu;   /* 关全部中断 */
        NVIC->ICPR[i] = 0xFFFFFFFFu;   /* 清全部挂起 */
    }
    SysTick->CTRL = 0u;
    SysTick->LOAD = 0u;
    SysTick->VAL  = 0u;
}

void BootJump_ToApplication(uint32_t app_base)
{
    uint32_t          app_msp;
    BootJumpEntry_t   app_entry;

    app_msp   = *(const volatile uint32_t *)(app_base);
    app_entry = (BootJumpEntry_t)(*(const volatile uint32_t *)(app_base + 4u));

    SCB->VTOR = app_base;              /* APP 自身也会设；这里保证入口前一致 */
    __set_MSP(app_msp);
    app_entry();                       /* 不返回 */
}
