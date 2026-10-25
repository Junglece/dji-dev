/* Bootloader和APP共用的引脚掩码及有效电平。 */
#ifndef SHARED_BOARD_PINS_H
#define SHARED_BOARD_PINS_H

/* 共享板级引脚，纯数字、不含HAL类型。引脚值是1u<<n的掩码，不是序号。
 * GPIOH：红PH12、绿PH11、蓝PH10，高有效；GPIOA0按键低有效，使用外部上拉。 */

#define BOARD_LED_PIN_R        0x1000u   /* PH12 = 1u<<12 */
#define BOARD_LED_PIN_G        0x0800u   /* PH11 = 1u<<11 */
#define BOARD_LED_PIN_B        0x0400u   /* PH10 = 1u<<10 */
#define BOARD_LED_ACTIVE_HIGH  1u        /* 1=SET 点亮；0=RESET 点亮 */

#define BOARD_KEY_PIN          0x0001u   /* PA0 = 1u<<0，按下为低电平 */

#endif /* SHARED_BOARD_PINS_H */
