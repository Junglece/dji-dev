/* 姿态消息的固定小端值容器与编解码。 */
#include "attitude_messages.h"

#include <string.h>

#define PROTO_ATTITUDE_OP_MAX PROTO_ATTITUDE_OP_SELFTEST

/* 按固定布局写入本消息字段，缓冲区和结果由调用者提供。 */
static void ProtoAttitude_PutF32(uint8_t *out, float value)
{
    (void)memcpy(out, &value, sizeof(value));
}

/* 按固定布局写入本消息字段，缓冲区和结果由调用者提供。 */
static void ProtoAttitude_PutU32(uint8_t *out, uint32_t value)
{
    out[0] = (uint8_t)(value & 0xFFu);
    out[1] = (uint8_t)((value >> 8) & 0xFFu);
    out[2] = (uint8_t)((value >> 16) & 0xFFu);
    out[3] = (uint8_t)((value >> 24) & 0xFFu);
}

typedef char ProtoAttitude_SnapshotSizeCheck
    [(sizeof(ProtoAttitudeSnapshot_t) == PROTO_ATTITUDE_SNAPSHOT_BYTES) ? 1 : -1];
typedef char ProtoAttitude_SelfTestSizeCheck
    [(sizeof(ProtoAttitudeSelfTest_t) == PROTO_ATTITUDE_SELFTEST_BYTES) ? 1 : -1];

/* 显式小端编码本消息字段，缓冲区和结果由调用者提供。 */
uint16_t ProtoAttitude_EncodeRequest(uint8_t *payload, uint16_t capacity, uint8_t op)
{
    if ((payload == 0) || (capacity < PROTO_ATTITUDE_QUERY_BYTES))
    {
        return 0u;
    }
    payload[0] = op;
    payload[1] = 0u;
    payload[2] = 0u;
    payload[3] = 0u;
    return PROTO_ATTITUDE_QUERY_BYTES;
}

/* 显式小端编码本消息字段，缓冲区和结果由调用者提供。 */
uint16_t ProtoAttitude_EncodeSnapshot(uint8_t *payload, uint16_t capacity,
                                      const ProtoAttitudeSnapshot_t *message)
{
    uint16_t index;

    if ((payload == 0) || (message == 0) || (capacity < PROTO_ATTITUDE_SNAPSHOT_BYTES))
    {
        return 0u;
    }
    for (index = 0u; index < 4u; ++index)
    {
        ProtoAttitude_PutF32(&payload[index * 4u], message->quat_wxyz[index]);
    }
    for (index = 0u; index < 3u; ++index)
    {
        ProtoAttitude_PutF32(&payload[16u + (index * 4u)], message->euler_rad[index]);
    }
    ProtoAttitude_PutU32(&payload[28], message->sample_ts_us);
    ProtoAttitude_PutU32(&payload[32], message->age_us);
    ProtoAttitude_PutU32(&payload[36], message->hard_resets);
    ProtoAttitude_PutU32(&payload[40], message->updates);
    ProtoAttitude_PutU32(&payload[44], message->coalesced);
    payload[48] = message->estimator;
    payload[49] = message->flags;
    payload[50] = message->aligned;
    payload[51] = 0u;
    return PROTO_ATTITUDE_SNAPSHOT_BYTES;
}

/* 显式小端编码本消息字段，缓冲区和结果由调用者提供。 */
uint16_t ProtoAttitude_EncodeSelfTest(uint8_t *payload, uint16_t capacity,
                                      const ProtoAttitudeSelfTest_t *message)
{
    uint16_t index;

    if ((payload == 0) || (message == 0) || (capacity < PROTO_ATTITUDE_SELFTEST_BYTES))
    {
        return 0u;
    }
    ProtoAttitude_PutU32(&payload[0], message->check_mask);
    ProtoAttitude_PutU32(&payload[4], message->hard_resets);
    ProtoAttitude_PutU32(&payload[8], message->updates);
    ProtoAttitude_PutU32(&payload[12], 0u);
    for (index = 0u; index < 4u; ++index)
    {
        ProtoAttitude_PutF32(&payload[16u + (index * 4u)], message->quat_a[index]);
        ProtoAttitude_PutF32(&payload[32u + (index * 4u)], message->quat_b[index]);
    }
    return PROTO_ATTITUDE_SELFTEST_BYTES;
}

/* 解码并校验本消息字段，缓冲区和结果由调用者提供。 */
int ProtoAttitude_DecodeRequest(const uint8_t *payload, uint16_t length, uint8_t *op)
{
    if ((payload == 0) || (op == 0) || (length != PROTO_ATTITUDE_QUERY_BYTES))
    {
        return 0;
    }
    if (payload[0] > PROTO_ATTITUDE_OP_MAX)
    {
        return 0;
    }
    *op = payload[0];
    return 1;
}
