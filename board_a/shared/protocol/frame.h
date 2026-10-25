#ifndef SHARED_PROTOCOL_FRAME_H
#define SHARED_PROTOCOL_FRAME_H

#include <stdint.h>

#include "protocol_ids.h"

/* 通用帧信封：与消息内容无关，APP 与 Bootloader 共用。
 * payload 字段布局由对应的 *_messages 模块定义，本模块不解释业务内容。
 *
 * 线格式（小端，全部按字节写，不做结构体映射）：
 *   +0   u16 magic    PROTO_FRAME_MAGIC
 *   +2   u8  msg_id   消息号
 *   +3   u8  status   请求恒 0；响应填 ProtoStatus_e
 *   +4   u16 seq      帧序号，响应原样回传
 *   +6   u16 length   payload 字节数
 *   +8   u32 op_id    会话/操作号
 *   +12  u32 value    msg_id 相关：offset / 能力 / 期望值 / 实测值
 *   +16  u8[length]   payload
 *   +16+length u16    CRC16(CCITT-FALSE)，覆盖 [0, 16+length)
 */

typedef struct
{
    uint8_t        msg_id;
    uint8_t        status;
    uint16_t       seq;
    uint16_t       length;
    uint32_t       op_id;
    uint32_t       value;
    const uint8_t *payload;   /* 指向解析器内部缓冲：必须在下次 FrameParser_Push 之前读完 */
} ProtoFrame_t;

typedef struct
{
    uint8_t  raw[PROTO_FRAME_MAX_BYTES];
    uint16_t count;
} FrameParser_t;

void FrameParser_Init(FrameParser_t *parser);

/* FrameParser_Push 的返回值。0/1 的取值与 P1 版一致，错误码是 P5.2a 从原来的
 * 单一 -1 拆出来的：上层要能把"CRC 错"和"长度非法"回成不同的状态码，
 * 而这两件事只有解析器自己知道。 */
#define FRAME_PUSH_MORE     0     /* 还需更多字节 */
#define FRAME_PUSH_FRAME    1     /* 得到完整且 CRC 正确的帧 */
#define FRAME_ERR_CRC       (-1)  /* 帧已收全，但 CRC16 不匹配 */
#define FRAME_ERR_LENGTH    (-2)  /* 头部声明的 payload 长度超过信封上限 */
#define FRAME_ERR_OVERFLOW  (-3)  /* 累计长度超过解析缓冲上限 */

/* 增量喂入一个字节。
 *   返回 FRAME_PUSH_FRAME：*frame 已填充且 payload 指向解析器内部缓冲，
 *                          必须在下次 Push 之前读完
 *   返回 FRAME_PUSH_MORE ：还需更多字节
 *   返回 FRAME_ERR_*     ：本帧被拒绝。msg_id/status/seq/length/op_id/value 一律已按
 *                          收到的头部填充（便于上层回状态码），payload 恒为 0
 */
int FrameParser_Push(FrameParser_t *parser, uint8_t byte, ProtoFrame_t *frame);

/* 组一帧，返回写入字节数（含帧头与 CRC16）；length > PROTO_MAX_PAYLOAD 时返回 0 */
uint16_t Frame_Build(uint8_t *out, uint8_t msg_id, uint8_t status, uint16_t seq,
                     uint32_t op_id, uint32_t value,
                     const uint8_t *payload, uint16_t length);

#endif /* SHARED_PROTOCOL_FRAME_H */
