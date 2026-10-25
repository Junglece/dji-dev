/* IMAGE_BEGIN/END和SESSION_FAILED载荷编解码。 */
#ifndef SHARED_PROTOCOL_OTA_MESSAGES_H
#define SHARED_PROTOCOL_OTA_MESSAGES_H

#include <stdint.h>

#define PROTO_OTA_IMAGE_BEGIN_BYTES    20u
#define PROTO_OTA_IMAGE_END_BYTES       8u
#define PROTO_OTA_SESSION_FAILED_BYTES  8u

typedef struct
{
    uint32_t target_profile;
    uint32_t image_size;
    uint32_t image_crc32;
    uint32_t firmware_version;
    uint16_t block_bytes;
    uint16_t reserved;
} ProtoOtaImageBegin_t;

typedef struct
{
    uint32_t image_size;
    uint32_t image_crc32;
} ProtoOtaImageEnd_t;

typedef struct
{
    uint32_t reason;
    uint32_t detail_value;
} ProtoOtaSessionFailed_t;

/* 本模块只处理字段布局、长度和小端转换；状态、Flash边界及业务取值由会话层校验。 */
int ProtoOta_DecodeImageBegin(const uint8_t *payload, uint16_t length,
                              ProtoOtaImageBegin_t *message);
int ProtoOta_DecodeImageEnd(const uint8_t *payload, uint16_t length,
                            ProtoOtaImageEnd_t *message);
uint16_t ProtoOta_EncodeSessionFailed(uint8_t *payload, uint16_t capacity,
                                      const ProtoOtaSessionFailed_t *message);

#endif /* SHARED_PROTOCOL_OTA_MESSAGES_H */
