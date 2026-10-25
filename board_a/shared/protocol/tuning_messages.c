#include "tuning_messages.h"

#include "bytes.h"

/* 线格式是按偏移显式写的，结构体只用于传值：一旦有人在中间插字段，
 * 长度会和声明的字节数不一致，这里直接编译失败。
 * 读取请求只有 which 一个有效字节，+1..+3 的保留字节是显式写 0 的，
 * 不对结构体做长度断言（结构体里没有它们）。 */
typedef char ProtoConfig_WriteSizeCheck
    [(sizeof(ProtoConfigWrite_t) == PROTO_CONFIG_WRITE_BYTES) ? 1 : -1];
typedef char ProtoConfig_SnapshotSizeCheck
    [(sizeof(ProtoConfigSnapshot_t) == PROTO_CONFIG_SNAPSHOT_BYTES) ? 1 : -1];

uint16_t ProtoConfig_EncodeReadRequest(uint8_t *payload, uint16_t capacity,
                                       const ProtoConfigRead_t *message)
{
    if ((payload == 0) || (message == 0) || (capacity < PROTO_CONFIG_READ_BYTES))
    {
        return 0u;
    }

    payload[0] = message->which;
    payload[1] = 0u;
    payload[2] = 0u;
    payload[3] = 0u;
    return PROTO_CONFIG_READ_BYTES;
}

uint16_t ProtoConfig_EncodeWriteRequest(uint8_t *payload, uint16_t capacity,
                                        const ProtoConfigWrite_t *message)
{
    uint8_t index;

    if ((payload == 0) || (message == 0) || (capacity < PROTO_CONFIG_WRITE_BYTES))
    {
        return 0u;
    }

    payload[0] = message->count;
    payload[1] = 0u;
    payload[2] = 0u;
    payload[3] = 0u;
    for (index = 0u; index < (uint8_t)PROTO_PARAM_COUNT; ++index)
    {
        Bytes_PutU32(&payload[4u + (uint16_t)index * 4u], message->values[index]);
    }
    return PROTO_CONFIG_WRITE_BYTES;
}

uint16_t ProtoConfig_EncodeSnapshot(uint8_t *payload, uint16_t capacity,
                                    const ProtoConfigSnapshot_t *message)
{
    uint8_t count;
    uint8_t index;

    if ((payload == 0) || (message == 0) || (capacity < PROTO_CONFIG_SNAPSHOT_BYTES))
    {
        return 0u;
    }

    count = message->count;
    if (count > (uint8_t)PROTO_PARAM_COUNT)
    {
        count = (uint8_t)PROTO_PARAM_COUNT;
    }

    Bytes_PutU32(&payload[0], message->revision);
    payload[4] = message->dirty;
    payload[5] = message->which;
    payload[6] = count;
    payload[7] = 0u;
    for (index = 0u; index < (uint8_t)PROTO_PARAM_COUNT; ++index)
    {
        Bytes_PutU32(&payload[8u + (uint16_t)index * 4u],
                     (index < count) ? message->values[index] : 0u);
    }
    return PROTO_CONFIG_SNAPSHOT_BYTES;
}

int ProtoConfig_DecodeWriteRequest(const uint8_t *payload, uint16_t length,
                                   ProtoConfigWrite_t *message)
{
    uint8_t index;

    if ((payload == 0) || (message == 0) || (length != PROTO_CONFIG_WRITE_BYTES))
    {
        return 0;
    }

    message->count = payload[0];
    if (message->count != (uint8_t)PROTO_PARAM_COUNT)
    {
        return 0;   /* 只接受完整候选 */
    }
    for (index = 0u; index < (uint8_t)PROTO_PARAM_COUNT; ++index)
    {
        message->values[index] = Bytes_GetU32(&payload[4u + (uint16_t)index * 4u]);
    }
    return 1;
}
