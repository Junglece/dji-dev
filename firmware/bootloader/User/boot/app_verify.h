/* APP边界、启动向量和完整镜像CRC检查。 */
#ifndef BOOTLOADER_USER_BOOT_APP_VERIFY_H
#define BOOTLOADER_USER_BOOT_APP_VERIFY_H

#include <stdint.h>

/* 向量与整镜像校验。上电只检查MSP/复位向量；OTA收尾才按已知长度检查整镜像CRC。 */

typedef enum
{
    APP_VERIFY_OK = 0,
    APP_VERIFY_ERR_BOUNDS,        /* 镜像长度非法 */
    APP_VERIFY_ERR_MSP,           /* 初始 SP 不在合法 RAM 区 */
    APP_VERIFY_ERR_RESET_VECTOR,  /* 复位向量 Thumb 位或范围非法 */
    APP_VERIFY_ERR_IMAGE_CRC,     /* 整镜像 CRC 与期望值不一致 */
    APP_VERIFY_ERR_FLASH_READ     /* Flash 端口读取/CRC 失败 */
} AppVerify_Result_e;

int  AppVerify_IsValidMsp(uint32_t stack_pointer);
int  AppVerify_IsValidResetHandler(uint32_t reset_handler, uint32_t image_size);
AppVerify_Result_e AppVerify_CheckImage(uint32_t image_size, uint32_t expected_crc32, uint32_t *out_actual_crc32);

#endif /* BOOTLOADER_USER_BOOT_APP_VERIFY_H */
