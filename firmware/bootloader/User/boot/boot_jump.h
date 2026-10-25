/* 跳转APP前的硬件清理及VTOR/MSP交接。 */
#ifndef BOOTLOADER_USER_BOOT_BOOT_JUMP_H
#define BOOTLOADER_USER_BOOT_BOOT_JUMP_H

#include <stdint.h>

void BootJump_Cleanup(void);                        /* 关中断、停外设、清挂起 */
void BootJump_ToApplication(uint32_t app_base);     /* 设置 VTOR/MSP 后跳转，不返回 */

#endif /* BOOTLOADER_USER_BOOT_BOOT_JUMP_H */
