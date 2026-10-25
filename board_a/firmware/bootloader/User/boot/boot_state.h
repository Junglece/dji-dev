#ifndef BOOTLOADER_USER_BOOT_BOOT_STATE_H
#define BOOTLOADER_USER_BOOT_BOOT_STATE_H

#include "boot_request.h"   /* 进入原因复用共享契约的 BootReason_e（唯一定义处） */

/* Bootloader 七状态；只描述启动与 OTA 阶段。
 * 进入原因 = BootReason_e（shared/boot_contract/boot_request.h）。
 *   CHECKING（按键/Boot Request 判定）、WAITING_UPGRADE（等待串口升级）、
 *   ERASING_APP / RECEIVING_IMAGE / VERIFYING_IMAGE（升级的擦除、接收与校验阶段）、
 *   READY_TO_BOOT（清理并跳转 APP）、ERROR（会话级故障）。
 */

typedef enum
{
    BOOT_STATE_CHECKING = 0,
    BOOT_STATE_WAITING_UPGRADE,
    BOOT_STATE_ERASING_APP,
    BOOT_STATE_RECEIVING_IMAGE,
    BOOT_STATE_VERIFYING_IMAGE,
    BOOT_STATE_READY_TO_BOOT,
    BOOT_STATE_ERROR
} BootState_e;

void BootState_Init(void);
void BootState_Run(void);      /* 正常则跳转 APP，不返回 */

#endif /* BOOTLOADER_USER_BOOT_BOOT_STATE_H */
