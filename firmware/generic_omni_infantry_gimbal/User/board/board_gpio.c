/* 本板GPIO映射、有效电平和实际读写，不识别按键事件或灯型。 */
#include "board_gpio.h"
#include "board_pins.h"
#include "stm32f4xx_hal.h"

/* 表索引对应逻辑端点；引脚模式仍由CubeMX初始化。 */
static const struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
    GPIO_PinState active_level;
} s_gpio[] = {
    {GPIOA, BOARD_KEY_PIN, GPIO_PIN_RESET},
    {GPIOH, BOARD_LED_PIN_G, BOARD_LED_ACTIVE_HIGH ? GPIO_PIN_SET : GPIO_PIN_RESET},
    {GPIOH, BOARD_LED_PIN_R, BOARD_LED_ACTIVE_HIGH ? GPIO_PIN_SET : GPIO_PIN_RESET},
    {GPIOH, BOARD_LED_PIN_B, BOARD_LED_ACTIVE_HIGH ? GPIO_PIN_SET : GPIO_PIN_RESET}
};

/* 把实际引脚电平转换为逻辑有效状态。 */
int BoardGpio_ReadActive(BoardGpioId_e id)
{
    if ((unsigned)id >= sizeof(s_gpio) / sizeof(s_gpio[0]))
        return 0;
    return HAL_GPIO_ReadPin(s_gpio[id].port, s_gpio[id].pin) == s_gpio[id].active_level;
}

/* 只写输出端点；启动故障指示也可在调度器启动前直接调用。 */
void BoardGpio_WriteActive(BoardGpioId_e id, int active)
{
    GPIO_PinState level;
    if ((unsigned)id >= sizeof(s_gpio) / sizeof(s_gpio[0]) || id == BOARD_GPIO_USER_BUTTON)
        return;
    level = active ? s_gpio[id].active_level :
                    (s_gpio[id].active_level == GPIO_PIN_SET ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(s_gpio[id].port, s_gpio[id].pin, level);
}
