/* APP向量表与进入Bootloader的交接入口。 */
#ifndef SYSTEM_BOOT_H
#define SYSTEM_BOOT_H

#include <stdint.h>

#include "app_image_layout.h"   /* APP_IMAGE_BASE_ADDR：向量表与跳转起点 */

/* APP与Bootloader交接：InitVtor须在HAL_Init前调用；RequestUpgrade仅供任务上下文调用，复位后不返回。 */

void SystemBoot_InitVtor(void);
void SystemBoot_RequestUpgrade(void);

#endif /* SYSTEM_BOOT_H */
