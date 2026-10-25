#ifndef SHARED_BOOT_CONTRACT_APP_IMAGE_LAYOUT_H
#define SHARED_BOOT_CONTRACT_APP_IMAGE_LAYOUT_H

#include <stdint.h>

/* APP 镜像的 Flash 地址布局（APP 与 Bootloader 共用）
 * 依据：ADR-004 —— APP 使用从固定起点到 Flash 末尾的完整可链接区。
 * 说明：target profile / 固件版本等仅 OTA 会话使用的常量，在实现 IMAGE BEGIN 时再加入，
 *       此处不留无使用者的定义。
 */

#define APP_IMAGE_BASE_ADDR   0x08020000u
#define APP_IMAGE_END_ADDR    0x08200000u                                   /* A 板 2 MB Flash 末尾（不含） */
#define APP_IMAGE_MAX_BYTES   (APP_IMAGE_END_ADDR - APP_IMAGE_BASE_ADDR)    /* 0x001E0000 = 1920 KB */
#define APP_IMAGE_MIN_BYTES   0x00000200u                                   /* F427 向量表取整 512 B */

#endif /* SHARED_BOOT_CONTRACT_APP_IMAGE_LAYOUT_H */
