/* 本底盘暂无外部中断设备；硬件回调不进入Device。 */
#include "stm32f4xx_hal.h"

/* 保留唯一EXTI组合点，不创建未使用的IMU消费者。 */
void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    (void)pin;
}
