/* 系统能力载荷的显式小端编码。 */
#ifndef SHARED_PROTOCOL_SYSTEM_MESSAGES_H
#define SHARED_PROTOCOL_SYSTEM_MESSAGES_H

#include <stdint.h>

/* PING / SESSION_START 响应：协议版本与当前端点支持的 OTA 数据块上限。 */
#define PROTO_SYSTEM_CAPABILITY_BYTES 4u

typedef struct
{
    uint16_t protocol_version;
    uint16_t ota_block_bytes;
} ProtoSystemCapability_t;

/* 显式写成小端字节，不直接发送 C 结构体。
 * 成功返回编码字节数；参数为空或容量不足返回 0。 */
uint16_t ProtoSystem_EncodeCapability(uint8_t *payload, uint16_t capacity,
                                      const ProtoSystemCapability_t *message);

#endif /* SHARED_PROTOCOL_SYSTEM_MESSAGES_H */
