#include "imu_service.h"
#include "timebase.h"

#include "main.h"      /* IMU_INT_Pin / KEY_Pin 由 CubeMX 生成 */
#include "stm32f4xx_hal.h"

/* 板级外部中断回调（ADR-018：我们的代码不写进 CubeMX 生成文件）。
 *
 * 为什么生成文件可以一行不改：生成的 EXTI9_5_IRQHandler / EXTI2_IRQHandler 里本来就有
 *   HAL_GPIO_EXTI_IRQHandler(IMU_INT_Pin / KEY_Pin);
 * 而 HAL 这一步会清标志，然后调用这里的弱回调 HAL_GPIO_EXTI_Callback()。我们只覆盖回调。
 *
 * 引脚事实（来源 Core/Src/gpio.c 与 Core/Inc/main.h；这两个脚在 .ioc 里有标签，所以
 * main.h 已经生成了宏，本文件直接用宏，不再像 C 板那样手写板级常量）：
 *   PB8 = MPU6600 数据就绪 -> EXTI9_5，抢占 6（迟了会漏样本）
 *   PB2 = 按键            -> EXTI2，  抢占 15（消抖在 button.c 的任务里做，这里不处理）
 *
 * 与 C 板的差异：C 板 BMI088 是两颗裸片、两个数据就绪脚（PC4 加计 / PC5 陀螺），各有各的
 * 回调；A 板 MPU6600 只有一个数据就绪脚，而且陀螺和加计属于同一次突发读，所以这里只调一次
 * ImuService_DataReadyFromISR()，由它同时点亮两条采样路径。
 *
 * 纪律（ADR-006）：回调里只记时刻、置位、发通知；不读 SPI、不解算、不打日志。 */

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == IMU_INT_Pin)
    {
        ImuService_DataReadyFromISR(Timebase_NowUs());
        return;
    }

    /* 按键（KEY_Pin）以及任何未使用的 EXTI：什么都不做，也不代偿。 */
}
