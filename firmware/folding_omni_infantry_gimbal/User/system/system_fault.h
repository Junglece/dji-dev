/* 系统启动阶段故障的分组红灯指示。 */
#ifndef SYSTEM_FAULT_H
#define SYSTEM_FAULT_H

#include <stdint.h>

/* 启动故障灯：按main记录的阶段分组闪红灯，不依赖RTOS或HAL时间。
 * 不提供复位原因诊断；Bootloader清理时可能清除RCC复位标志。 */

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

#endif /* SYSTEM_FAULT_H */
