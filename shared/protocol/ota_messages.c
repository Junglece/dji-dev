/* IMAGE_BEGIN/END和SESSION_FAILED载荷编解码。 */
#include "ota_messages.h"

#include "bytes.h"

/* 解码并校验本消息字段，缓冲区和结果由调用者提供。 */
int ProtoOta_DecodeImageBegin(const uint8_t *payload, uint16_t length,
                              ProtoOtaImageBegin_t *message)
{
    if ((payload == 0) || (message == 0) ||
        (length != PROTO_OTA_IMAGE_BEGIN_BYTES))
    {
        return 0;
    }

    message->target_profile   = Bytes_GetU32(&payload[0]);
    message->image_size       = Bytes_GetU32(&payload[4]);
    message->image_crc32      = Bytes_GetU32(&payload[8]);
    message->firmware_version = Bytes_GetU32(&payload[12]);
    message->block_bytes      = Bytes_GetU16(&payload[16]);
    message->reserved         = Bytes_GetU16(&payload[18]);
    return 1;
}

/* 解码并校验本消息字段，缓冲区和结果由调用者提供。 */
int ProtoOta_DecodeImageEnd(const uint8_t *payload, uint16_t length,
                            ProtoOtaImageEnd_t *message)
{
    if ((payload == 0) || (message == 0) ||
        (length != PROTO_OTA_IMAGE_END_BYTES))
    {
        return 0;
    }

    message->image_size  = Bytes_GetU32(&payload[0]);
    message->image_crc32 = Bytes_GetU32(&payload[4]);
    return 1;
}

/* 显式小端编码本消息字段，缓冲区和结果由调用者提供。 */
uint16_t ProtoOta_EncodeSessionFailed(uint8_t *payload, uint16_t capacity,
                                      const ProtoOtaSessionFailed_t *message)
{
    if ((payload == 0) || (message == 0) ||
        (capacity < PROTO_OTA_SESSION_FAILED_BYTES))
    {
        return 0u;
    }

    Bytes_PutU32(&payload[0], message->reason);
    Bytes_PutU32(&payload[4], message->detail_value);
    return PROTO_OTA_SESSION_FAILED_BYTES;
}
