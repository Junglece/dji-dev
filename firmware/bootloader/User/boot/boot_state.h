/* Bootloader启动决定、灯效与升级主循环。 */
#ifndef BOOTLOADER_USER_BOOT_BOOT_STATE_H
#define BOOTLOADER_USER_BOOT_BOOT_STATE_H

#include "boot_request.h"   /* 进入原因复用共享契约的 BootReason_e（唯一定义处） */

/* Bootloader启动/灯效状态。进入原因单独使用BootReason_e；升级阶段由UpgradeSession维护。 */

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
