/* F407 APP Flash范围、扇区擦除、字编程和读回。 */
#ifndef BOOTLOADER_USER_BOARD_FLASH_PORT_H
#define BOOTLOADER_USER_BOARD_FLASH_PORT_H

#include <stdint.h>

/* F407 Flash端口：APP扇区5..11的擦除、字编程、读回和CRC。
 * 仅在主循环调用，不在ISR擦写；Bootloader和保留区不得被写入。 */

#define FLASH_PORT_SECTOR_COUNT     12u
#define FLASH_PORT_APP_FIRST_SECTOR 5u
#define FLASH_PORT_APP_LAST_SECTOR  11u

typedef enum
{
    FLASH_PORT_OK = 0,
    FLASH_PORT_ERR_PARAM,
    FLASH_PORT_ERR_RANGE,     /* 越界或落在保护区 */
    FLASH_PORT_ERR_ALIGN,     /* 地址/长度非 4 字节对齐 */
    FLASH_PORT_ERR_UNLOCK,
    FLASH_PORT_ERR_ERASE,
    FLASH_PORT_ERR_PROGRAM,
    FLASH_PORT_ERR_VERIFY,
    FLASH_PORT_ERR_LOCK
} FlashPortResult_e;

FlashPortResult_e FlashPort_Unlock(void);
FlashPortResult_e FlashPort_Lock(void);

uint32_t          FlashPort_GetSector(uint32_t address);       /* 地址 -> 扇区号；非法地址返回 0xFFFFFFFF */
int               FlashPort_IsAppAddress(uint32_t address, uint32_t length);

FlashPortResult_e FlashPort_EraseSector(uint32_t sector);      /* 擦除单个扇区（仅 APP 区 5..11） */
FlashPortResult_e FlashPort_Program(uint32_t address, const uint8_t *data, uint32_t length);  /* 按 32 位字写入 */
FlashPortResult_e FlashPort_Verify(uint32_t address, const uint8_t *data, uint32_t length);   /* 写后读回比对 */
FlashPortResult_e FlashPort_Crc32(uint32_t address, uint32_t length, uint32_t *out_crc);      /* 流式整镜像 CRC */

#endif /* BOOTLOADER_USER_BOARD_FLASH_PORT_H */
