/* 本板逻辑GPIO读写；实际引脚和有效电平不进入Device。 */
#ifndef BOARD_GPIO_H
#define BOARD_GPIO_H

typedef enum
{
    BOARD_GPIO_USER_BUTTON = 0,
    BOARD_GPIO_LED_GREEN,
    BOARD_GPIO_LED_RED,
    BOARD_GPIO_LED_BLUE
} BoardGpioId_e;

/* 返回逻辑有效状态0/1；不做消抖，非法端点返回0。 */
int BoardGpio_ReadActive(BoardGpioId_e id);
/* 设置输出逻辑有效状态；非法端点或输入端点不写硬件，不依赖RTOS。 */
void BoardGpio_WriteActive(BoardGpioId_e id, int active);

#endif
