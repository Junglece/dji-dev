#ifndef APP_USER_FRAMEWORK_SYSTEM_FAULT_H
#define APP_USER_FRAMEWORK_SYSTEM_FAULT_H

#include <stdint.h>

/* 启动期故障的显示。
 *
 * 解决的问题：板子起不来时只看到一片黑，分不清是时钟配错还是外设初始化失败。
 * 做法：main.c 在固定位置记录"当前启动阶段"，Error_Handler() 用红灯闪出阶段码。
 *
 * 约束：必须在调度器启动之前就能工作，因此
 *   - 不依赖 FreeRTOS；
 *   - 延时不用 HAL_GetTick()（HAL 时基本身可能就是挂掉的原因），只用粗延时；
 *   - 只使用 GPIO。
 *
 * 明确不做：复位原因（POR/PIN/软件/看门狗）。
 *   实测（2026-09-18）：复位瞬间 RCC->CSR = 0x14000000（SFTRSTF|PINRSTF）标志确实置起，
 *   但 Bootloader + APP 跑完后变成 0，APP 侧永远只能读到"未知"。原因是
 *   bootloader/User/boot/boot_jump.c 跳转前调用 HAL_RCC_DeInit()，它的有效实现在
 *   Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc_ex.c，末尾执行
 *   SET_BIT(RCC->CSR, RCC_CSR_RMVF) 清掉全部复位标志。
 *   要恢复必须先设计 Bootloader 在清除前把原因传给 APP（独立决策）；
 *   在此之前不要在 APP 里重新实现复位原因读取，也不要给"未知"编一个灯效。 */

/* 启动阶段：Error_Handler() 用它区分"死在哪一段"，闪码次数即枚举值。 */
typedef enum
{
    SYSTEM_STAGE_HAL = 1,          /* HAL_Init 之前/之中 */
    SYSTEM_STAGE_CLOCK = 2,        /* SystemClock_Config */
    SYSTEM_STAGE_PERIPHERAL = 3    /* MX_xxx_Init 系列 */
} SystemBootStage_e;

/* 记录当前启动阶段；由 main.c 在固定位置调用。 */
void SystemFault_SetStage(SystemBootStage_e stage);

/* 启动期致命失败：按当前阶段码闪红灯，然后死循环，不返回。 */
void SystemFault_ReportBootFault(void);

#endif /* APP_USER_FRAMEWORK_SYSTEM_FAULT_H */
