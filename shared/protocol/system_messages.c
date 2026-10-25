/* 系统能力载荷的显式小端编码。 */
#include "system_messages.h"

#include "bytes.h"

/* 显式小端编码本消息字段，缓冲区和结果由调用者提供。 */
uint16_t ProtoSystem_EncodeCapability(uint8_t *payload, uint16_t capacity,
                                      const ProtoSystemCapability_t *message)
{
    if ((payload == 0) || (message == 0) ||
        (capacity < PROTO_SYSTEM_CAPABILITY_BYTES))
    {
        return 0u;
    }

    Bytes_PutU16(&payload[0], message->protocol_version);
    Bytes_PutU16(&payload[2], message->ota_block_bytes);
    return PROTO_SYSTEM_CAPABILITY_BYTES;
}
