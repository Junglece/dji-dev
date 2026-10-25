#ifndef APP_USER_BOARD_APP_LED_H
#define APP_USER_BOARD_APP_LED_H

#include <stdint.h>

/* APP 绿灯：启动时先给"双闪-停顿"3 组作为启动灯型，之后转 2Hz 心跳。
 * 启动灯型存在的理由：它证明"新固件确实跑起来了"，而 Bootloader 侧不再为升级成功
 * 添加任何等待（见升级协议：成功后立即跳转）。灯色不表达业务身份，
 * 所以用时间图案区分，与等待（1Hz）和心跳（2Hz）都能一眼分开。
 * 引脚常量来自 shared/board_pins.h（与 Bootloader 共用同一份数值）。 */

void AppLed_Init(void);
void AppLed_Tick(uint32_t now_ms);   /* 主循环调用，非阻塞 */

#endif /* APP_USER_BOARD_APP_LED_H */
