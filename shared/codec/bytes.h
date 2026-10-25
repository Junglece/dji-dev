/* 显式小端标量读写，不访问未对齐结构体。 */
#ifndef SHARED_CODEC_BYTES_H
#define SHARED_CODEC_BYTES_H

#include <stdint.h>

/* 小端标量读写，不使用结构体映射。调用者须保证缓冲至少有2或4字节；布局校验属于消息层。 */

static inline void Bytes_PutU16(uint8_t *out, uint16_t value)
{
    out[0] = (uint8_t)(value & 0xFFu);
    out[1] = (uint8_t)((value >> 8) & 0xFFu);
}

static inline void Bytes_PutU32(uint8_t *out, uint32_t value)
{
    out[0] = (uint8_t)(value & 0xFFu);
    out[1] = (uint8_t)((value >> 8) & 0xFFu);
    out[2] = (uint8_t)((value >> 16) & 0xFFu);
    out[3] = (uint8_t)((value >> 24) & 0xFFu);
}

static inline uint16_t Bytes_GetU16(const uint8_t *in)
{
    return (uint16_t)((uint16_t)in[0] | ((uint16_t)in[1] << 8));
}

static inline uint32_t Bytes_GetU32(const uint8_t *in)
{
    return ((uint32_t)in[0]) |
           ((uint32_t)in[1] << 8) |
           ((uint32_t)in[2] << 16) |
           ((uint32_t)in[3] << 24);
}

#endif /* SHARED_CODEC_BYTES_H */
