/* 本板外部中断到设备的固定桥接；不采样或计算算法。 */
#include "device/bmi088/bmi088.h"
#include "stm32f4xx_hal.h"
#include "system_timebase_1mhz.h"

/* PC5接gyro DRDY，只转交时刻；设备自行忽略初始化完成前的通知。 */
void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    if (pin == GPIO_PIN_5)
        Bmi088_GyroDrdyFromISR(SystemTimebase_NowUs());
}
