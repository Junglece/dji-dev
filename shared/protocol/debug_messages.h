/* 变量目录、读写与选定流的显式小端线格式。 */
#ifndef SHARED_PROTOCOL_DEBUG_MESSAGES_H
#define SHARED_PROTOCOL_DEBUG_MESSAGES_H

#include <stdint.h>
#include <string.h>
#include "bytes.h"
#include "protocol_ids.h"

/* 固定小端布局；值槽均为 4 字节原始位，不传 C 结构体或 RAM 地址。
 * 目录 68B: version,total,index,id(u16各), type,access(u8各), reserved(u16),
 * default,min,max(u32位各), name[32],unit[12]（ASCII、零终止）。
 * READ 请求: id(u16),reserved(u16)；响应 8B: id,type,valid,value_bits。
 * WRITE 请求 8B: id(u16),type(u8),reserved(u8),value_bits(u32)；同 READ 响应。
 * STREAM 请求: op,count(u8各),hz,duration_ms,reserved(u16各),token(u32),ids[u16*count]。
 * START op=1，duration_ms=0 连续直到 STOP/OTA/复位；1..30000 为限时测试。
 * STOP op=0且其余字段为0。ACK 空载荷，value=token。
 * 样本: timestamp_us(u32),valid_mask(u16),count(u8),reserved(u8),values[u32*count]；
 * 信封 op_id=token，seq 为尝试发送序号，value=0。 */
#define PROTO_DEBUG_VERSION          1u
#define PROTO_DEBUG_DESCRIPTOR_BYTES 68u
#define PROTO_DEBUG_VALUE_BYTES      8u
#define PROTO_DEBUG_STREAM_BASE_BYTES 12u
#define PROTO_DEBUG_SAMPLE_BASE_BYTES 8u
#define PROTO_DEBUG_MAX_CHANNELS     16u
#define PROTO_DEBUG_MAX_EXPORTS      64u
#define PROTO_DEBUG_MAX_HZ           1000u
#define PROTO_DEBUG_BYTE_BUDGET      60000u
#define PROTO_DEBUG_DURATION_MAX_MS  30000u
#define PROTO_DEBUG_F32              1u
#define PROTO_DEBUG_I32              2u
#define PROTO_DEBUG_U32              3u
#define PROTO_DEBUG_BOOL             4u
#define PROTO_DEBUG_READ_ONLY        0u
#define PROTO_DEBUG_READ_WRITE       1u

typedef struct
{
    uint16_t id;
    uint8_t type;
    uint8_t access;
    uint32_t default_bits;
    uint32_t min_bits;
    uint32_t max_bits;
    char name[32];
    char unit[12];
} ProtoDebugDescriptor_t;

typedef struct
{
    uint8_t op;
    uint8_t count;
    uint16_t hz;
    uint16_t duration_ms;
    uint32_t token;
    uint16_t ids[PROTO_DEBUG_MAX_CHANNELS];
} ProtoDebugStream_t;

static inline uint32_t ProtoDebug_FloatBits(float value)
{
    uint32_t bits;
    (void)memcpy(&bits, &value, sizeof(bits));
    return bits;
}

static inline uint16_t ProtoDebug_EncodeDescriptor(uint8_t *out, uint16_t total,
                                                  uint16_t index,
                                                  const ProtoDebugDescriptor_t *item)
{
    (void)memset(out, 0, PROTO_DEBUG_DESCRIPTOR_BYTES);
    Bytes_PutU16(out, PROTO_DEBUG_VERSION);
    Bytes_PutU16(&out[2], total);
    Bytes_PutU16(&out[4], index);
    Bytes_PutU16(&out[6], item->id);
    out[8] = item->type;
    out[9] = item->access;
    Bytes_PutU32(&out[12], item->default_bits);
    Bytes_PutU32(&out[16], item->min_bits);
    Bytes_PutU32(&out[20], item->max_bits);
    (void)memcpy(&out[24], item->name, sizeof(item->name));
    (void)memcpy(&out[56], item->unit, sizeof(item->unit));
    return PROTO_DEBUG_DESCRIPTOR_BYTES;
}

static inline int ProtoDebug_DecodeStream(const uint8_t *in, uint16_t length,
                                         ProtoDebugStream_t *out)
{
    uint8_t i;
    if ((length < PROTO_DEBUG_STREAM_BASE_BYTES) ||
        (in[1] > PROTO_DEBUG_MAX_CHANNELS) || (Bytes_GetU16(&in[6]) != 0u) ||
        (length != (uint16_t)(PROTO_DEBUG_STREAM_BASE_BYTES + 2u * in[1])))
    {
        return 0;
    }
    (void)memset(out, 0, sizeof(*out));
    out->op = in[0];
    out->count = in[1];
    out->hz = Bytes_GetU16(&in[2]);
    out->duration_ms = Bytes_GetU16(&in[4]);
    out->token = Bytes_GetU32(&in[8]);
    if (out->op == 0u)
    {
        return ((out->count == 0u) && (out->hz == 0u) &&
                (out->duration_ms == 0u) && (out->token == 0u)) ? 1 : 0;
    }
    if ((out->op != 1u) || (out->count == 0u) || (out->hz == 0u) ||
        (out->hz > PROTO_DEBUG_MAX_HZ) || ((1000u % out->hz) != 0u) ||
        (out->duration_ms > PROTO_DEBUG_DURATION_MAX_MS) ||
        (out->token == 0u) ||
        ((18u + PROTO_DEBUG_SAMPLE_BASE_BYTES + 4u * out->count) * out->hz >
         PROTO_DEBUG_BYTE_BUDGET))
    {
        return 0;
    }
    for (i = 0u; i < out->count; ++i)
    {
        out->ids[i] = Bytes_GetU16(&in[PROTO_DEBUG_STREAM_BASE_BYTES + 2u * i]);
    }
    return 1;
}
#endif
