#ifndef SHARED_CODEC_BYTES_H
#define SHARED_CODEC_BYTES_H

#include <stdint.h>

/* 小端字节序读写。
 *
 * 协议线格式与各消息 payload 全部按字节读写、不做结构体映射（见 frame.h），
 * 那些"值 <-> 字节"的转换全仓库只保留这一份实现；此前 frame.c、upgrade_session.c、
 * host_link.c 各写了一套，属于同一件事三种写法。
 *
 * static inline + 纯头文件：不新增编译单元，也不需要改 Keil 工程文件。
 * 不检查缓冲区边界——调用方保证 in/out 至少有 2/4 字节。
 */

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
