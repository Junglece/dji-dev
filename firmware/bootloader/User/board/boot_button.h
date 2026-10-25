/* Bootloader上电按键强制升级入口。 */
#ifndef BOOTLOADER_USER_BOARD_BOOT_BUTTON_H
#define BOOTLOADER_USER_BOARD_BOOT_BUTTON_H

#include <stdint.h>

/* 按键 PA0（按下=低；旧工程用 EXTI0 下降沿，见 Bsp/Src/bsp_exti.c）。
 * Bootloader 采用轮询：上电按住 2s 强制进入升级；未按只消抖、不等待。
 */

#define BOOT_BUTTON_DEBOUNCE_MS   30u
#define BOOT_BUTTON_FORCE_HOLD_MS 2000u

int BootButton_IsPressedRaw(void);
int BootButton_IsPressedDebounced(uint32_t sample_ms);
int BootButton_ForceEntryRequested(void);   /* 1=强制进 Bootloader；仅按住时最多阻塞约 2s */

#endif /* BOOTLOADER_USER_BOARD_BOOT_BUTTON_H */
