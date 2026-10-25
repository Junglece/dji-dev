/* Bootloader与APP共用的APP Flash起止地址和长度边界。 */
#ifndef SHARED_BOOT_CONTRACT_APP_IMAGE_LAYOUT_H
#define SHARED_BOOT_CONTRACT_APP_IMAGE_LAYOUT_H

#include <stdint.h>

/* APP固定Flash可链接范围，供Bootloader与所有APP共同使用；结束地址为不含上界。 */

#define APP_IMAGE_BASE_ADDR   0x08020000u
#define APP_IMAGE_END_ADDR    0x08100000u                                   /* Flash 末尾（不含） */
#define APP_IMAGE_MAX_BYTES   (APP_IMAGE_END_ADDR - APP_IMAGE_BASE_ADDR)    /* 0x000E0000 = 896KB */
#define APP_IMAGE_MIN_BYTES   0x00000200u                                   /* F407 向量表 16+82 项≈392B，取整 512B */

#endif /* SHARED_BOOT_CONTRACT_APP_IMAGE_LAYOUT_H */
