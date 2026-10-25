/* 单槽APP升级存储，首块暂存、完整校验后最后写入MSP。 */
#ifndef BOOTLOADER_USER_SERVICE_IMAGE_STORE_H
#define BOOTLOADER_USER_SERVICE_IMAGE_STORE_H

#include <stdint.h>

/* 单槽镜像存储所有者：擦除、顺序写入、重发比对、CRC/向量复核和最终提交。
 * 不解析串口帧；存储结果由升级会话映射为协议状态码。 */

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
