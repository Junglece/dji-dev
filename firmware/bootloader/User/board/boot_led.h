/* Bootloader启动和升级阶段的非阻塞指示。 */
#ifndef BOOTLOADER_USER_BOARD_BOOT_LED_H
#define BOOTLOADER_USER_BOARD_BOOT_LED_H

#include <stdint.h>

/* Bootloader灯效：等待升级黄慢闪，擦除/接收/验证绿快闪，会话失败红快闪。
 * 正常跳转不等待灯效，蓝灯不用；红慢闪仅保留枚举，没有当前状态使用它。 */

typedef enum
{
    BOOT_LED_OFF = 0,
    BOOT_LED_YELLOW_SLOW,    /* 500ms 半周期；黄 = 红 + 绿 */
    BOOT_LED_GREEN_FAST,     /* 100ms 半周期 */
    BOOT_LED_RED_SLOW,       /* 500ms 半周期；预留：当前无调用者 */
    BOOT_LED_RED_FAST        /* 100ms 半周期 */
} BootLedPattern_e;

void BootLed_Init(void);
void BootLed_SetPattern(BootLedPattern_e pattern);
void BootLed_Tick(uint32_t now_ms);                                  /* 主循环调用，非阻塞 */

#endif /* BOOTLOADER_USER_BOARD_BOOT_LED_H */
