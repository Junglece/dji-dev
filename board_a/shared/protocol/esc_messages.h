#ifndef SHARED_PROTOCOL_ESC_MESSAGES_H
#define SHARED_PROTOCOL_ESC_MESSAGES_H

#include <stdint.h>

/* 八路 PWM 电调：线格式定义（固件与上位机共用这一份真源）。
 *
 * CAN1 总线帧（标准帧，DLC=8，小端）：
 *   0x130  ch1..ch4 命令：4 × u16 = 脉宽 µs（1000..2000）
 *   0x131  ch5..ch8 命令：同上
 *   0x132  ch1..ch4 回传：4 × i16 = 实际脉宽 − 1500（−500..+500 µs）
 *   0x133  ch5..ch8 回传：同上
 * 主机串口（UART7）调试：
 *   0x51   台架直发：8 × u16 = 脉宽 µs（16 B）
 *   0x52   读快照：响应 56 B（见 EscStatusSnapshot_t）
 *
 * 契约见 docs/architecture/RM_BoardA_八路PWM电调与CAN控制协议_v1.0.md。
 * 改任何长度或字段顺序都要同步上位机固定向量与测试，没有代码生成兜底。 */

#define PROTO_ESC_CHANNELS        8u
#define PROTO_ESC_PER_FRAME       4u
#define PROTO_ESC_BENCH_BYTES     (2u * PROTO_ESC_CHANNELS)   /* 16 B */
#define PROTO_ESC_CMD_FRAME_BYTES 8u
#define PROTO_ESC_FB_FRAME_BYTES  8u
#define PROTO_ESC_SNAPSHOT_BYTES  56u
#define PROTO_ESC_PULSE_CENTER_US 1500u
#define PROTO_ESC_STATUS_REQUEST_BYTES 4u   /* 0x52 请求：op + 保留 3B */

#define PROTO_ESC_CMD_ID_LOW      0x130u   /* ch1..ch4 命令 */
#define PROTO_ESC_CMD_ID_HIGH     0x131u   /* ch5..ch8 命令 */
#define PROTO_ESC_FB_ID_LOW       0x132u   /* ch1..ch4 实际脉宽回传 */
#define PROTO_ESC_FB_ID_HIGH      0x133u   /* ch5..ch8 实际脉宽回传 */

/* 0x52 快照：字段顺序与偏移是协议的一部分（见下方 pack 函数逐字段显式打包）。 */
typedef struct
{
    uint16_t target_us[PROTO_ESC_CHANNELS];   /* +0  .. +15 */
    uint16_t actual_us[PROTO_ESC_CHANNELS];   /* +16 .. +31 */
    uint32_t last_rx_timestamp_us;            /* +32 */
    uint32_t frames_ok;                       /* +36 */
    uint32_t frames_rejected;                 /* +40 */
    uint32_t timeout_events;                  /* +44 */
    uint32_t clamp_count;                     /* +48 */
    uint8_t  online;                          /* +52 */
    uint8_t  phase;                           /* +53 */
    uint8_t  reserved[2];                     /* +54..+55 */
} EscStatusSnapshot_t;

typedef struct
{
    uint16_t pulse_us[PROTO_ESC_CHANNELS];
} EscBenchCommand_t;

/* 0x51 请求：长度必须正好 16 B。合法返回 1 并填 out；否则返回 0 且 out 不变。 */
int EscMessages_DecodeBench(const uint8_t *payload, uint16_t length, EscBenchCommand_t *out);

/* 0x52 响应：容量必须 >= 56。返回写入字节数；容量不足返回 0。 */
uint16_t EscMessages_EncodeSnapshot(const EscStatusSnapshot_t *data, uint8_t *out, uint16_t capacity);

#endif /* SHARED_PROTOCOL_ESC_MESSAGES_H */
