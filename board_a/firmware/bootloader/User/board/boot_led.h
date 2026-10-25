#ifndef BOOTLOADER_USER_BOARD_BOOT_LED_H
#define BOOTLOADER_USER_BOARD_BOOT_LED_H

#include <stdint.h>

/* A 板 Bootloader 双灯：等待升级红绿同时慢闪，擦写/接收/验证绿快闪，
 * 会话失败红快闪，普通启动不点灯。红慢闪当前无调用者。
 * 红=PE11，绿=PF14；有效电平在 shared/board_pins.h，上板后复核。
 */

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
