#ifndef APP_USER_BOARD_APP_BOOT_H
#define APP_USER_BOARD_APP_BOOT_H

#include <stdint.h>

#include "app_image_layout.h"   /* APP_IMAGE_BASE_ADDR：向量表与跳转起点 */

/* APP 侧与 Bootloader 交接的两个板级入口：
 *   AppBoot_InitVtor()      —— 把向量表重定位到 APP 起点，必须在 HAL_Init() 之前调用；
 *   AppBoot_RequestUpgrade() —— 请求进入 Bootloader 的唯一入口，不返回。
 *
 * "什么时候该请求"由调用方决定（主机命令、按键长按……），"进 Bootloader 要做哪几步"
 * 只在这里定义一次，避免多个入口各自复制安全动作的顺序。 */

void AppBoot_InitVtor(void);
void AppBoot_RequestUpgrade(void);

#endif /* APP_USER_BOARD_APP_BOOT_H */
