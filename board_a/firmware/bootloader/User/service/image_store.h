#ifndef BOOTLOADER_USER_SERVICE_IMAGE_STORE_H
#define BOOTLOADER_USER_SERVICE_IMAGE_STORE_H

#include <stdint.h>

/* 单槽 APP 镜像存储。
 *
 * 本模块拥有一次镜像写入的全部 Flash 生命周期：按镜像大小擦除、逐块写入与
 * 幂等重发判断、整镜像 CRC/向量复核，以及初始 SP 最后写入的原子提交。
 * 它不认识串口帧和协议状态码，只返回存储层结果给 upgrade_session 映射。
 */

typedef enum
{
    IMAGE_STORE_OK = 0,
    IMAGE_STORE_ERR_SIZE,
    IMAGE_STORE_ERR_OFFSET,
    IMAGE_STORE_ERR_CONFLICT,
    IMAGE_STORE_ERR_ERASE,
    IMAGE_STORE_ERR_PROGRAM,
    IMAGE_STORE_ERR_CRC32,
    IMAGE_STORE_ERR_VECTOR,
    IMAGE_STORE_ERR_INTERNAL   /* 预留：当前没有返回它的路径 */
} ImageStoreResult_e;

void               ImageStore_Reset(void);
ImageStoreResult_e ImageStore_Begin(uint32_t image_size);
ImageStoreResult_e ImageStore_Write(uint32_t offset, const uint8_t *payload,
                                    uint32_t length);
ImageStoreResult_e ImageStore_Finalize(uint32_t expected_crc32,
                                       uint32_t *out_actual_crc32);
uint32_t           ImageStore_NextOffset(void);

#endif /* BOOTLOADER_USER_SERVICE_IMAGE_STORE_H */
