/* 16B信封与CRC16增量编解码，不解释payload。 */
#include "frame.h"

#include "bytes.h"
#include "crc16_ccitt.h"

/* 清空增量帧解析器，不保留上一帧payload。 */
void FrameParser_Init(FrameParser_t *parser)
{
    parser->count = 0u;
}

/* 同步字不匹配时丢掉缓冲里最早的字节，使解析器总能重新对齐 */
static void FrameParser_Resync(FrameParser_t *parser)
{
    uint16_t i;

    while ((parser->count >= 2u) &&
           (Bytes_GetU16(&parser->raw[0]) != PROTO_FRAME_MAGIC))
    {
        for (i = 1u; i < parser->count; ++i)
        {
            parser->raw[i - 1u] = parser->raw[i];
        }
        parser->count--;
    }
}

/* 头部已收全（或本帧已被判定为非法）时按收到的头部填充。
 * 任何错误返回都先调用它，使上层无条件能拿到 msg_id 和 seq 回状态码。 */
static void FrameParser_FillHeader(const FrameParser_t *parser, ProtoFrame_t *frame)
{
    frame->msg_id  = parser->raw[2];
    frame->status  = parser->raw[3];
    frame->seq     = Bytes_GetU16(&parser->raw[4]);
    frame->length  = Bytes_GetU16(&parser->raw[6]);
    frame->op_id   = Bytes_GetU32(&parser->raw[8]);
    frame->value   = Bytes_GetU32(&parser->raw[12]);
    frame->payload = 0;   /* 0 表示本次数据不可信 */
}

/* 输入一个字节，完成时返回借用的帧视图，错误时返回具体负值。 */
int FrameParser_Push(FrameParser_t *parser, uint8_t byte, ProtoFrame_t *frame)
{
    uint16_t length;
    uint16_t total;

    FrameParser_Resync(parser);

    if (parser->count >= PROTO_FRAME_MAX_BYTES)
    {
        parser->count = 0u;
        FrameParser_FillHeader(parser, frame);   /* 已收到的字节数超过头部 */
        return FRAME_ERR_OVERFLOW;
    }
    parser->raw[parser->count] = byte;
    parser->count++;

    if (parser->count < PROTO_HEADER_BYTES)
    {
        return FRAME_PUSH_MORE;
    }

    FrameParser_FillHeader(parser, frame);
    length = frame->length;

    if (length > PROTO_MAX_PAYLOAD)
    {
        parser->count = 0u;
        return FRAME_ERR_LENGTH;
    }

    total = (uint16_t)(PROTO_HEADER_BYTES + length + PROTO_CRC_BYTES);
    if (parser->count < total)
    {
        return FRAME_PUSH_MORE;
    }

    if (Bytes_GetU16(&parser->raw[total - PROTO_CRC_BYTES]) !=
        Crc16Ccitt_Compute(parser->raw, (uint32_t)(total - PROTO_CRC_BYTES)))
    {
        parser->count = 0u;
        return FRAME_ERR_CRC;
    }

    frame->payload = &parser->raw[PROTO_HEADER_BYTES];

    parser->count = 0u;   /* payload 已指向缓冲内部，调用方读完前不得再 Push */
    return FRAME_PUSH_FRAME;
}

/* 按固定小端信封和CRC16构建帧，非法长度返回0。 */
uint16_t Frame_Build(uint8_t *out, uint8_t msg_id, uint8_t status, uint16_t seq,
                     uint32_t op_id, uint32_t value,
                     const uint8_t *payload, uint16_t length)
{
    uint16_t i;
    uint16_t total;

    if (length > PROTO_MAX_PAYLOAD)
    {
        return 0u;
    }

    Bytes_PutU16(&out[0], PROTO_FRAME_MAGIC);
    out[2] = msg_id;
    out[3] = status;
    Bytes_PutU16(&out[4], seq);
    Bytes_PutU16(&out[6], length);
    Bytes_PutU32(&out[8], op_id);
    Bytes_PutU32(&out[12], value);
    for (i = 0u; i < length; ++i)
    {
        out[PROTO_HEADER_BYTES + i] = payload[i];
    }

    total = (uint16_t)(PROTO_HEADER_BYTES + length);
    Bytes_PutU16(&out[total], Crc16Ccitt_Compute(out, (uint32_t)total));

    return (uint16_t)(total + PROTO_CRC_BYTES);
}
