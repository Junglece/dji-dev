#ifndef SHARED_PROTOCOL_TUNING_MESSAGES_H
#define SHARED_PROTOCOL_TUNING_MESSAGES_H

#include <stdint.h>

/* 调参段（0x40..0x7F）的参数读写消息：显式小端、固定长度、不引入 TLV（ADR-013）。
 *
 * 三个消息共用一份参数表与同一种快照响应：
 *   CONFIG_READ(0x41)  主机 -> APP：读活动值或源码默认值
 *   CONFIG_WRITE(0x42) 主机 -> APP：提交**完整候选**，全部合法才原子生效
 *   CONFIG_RESET(0x43) 主机 -> APP：把源码默认值恢复到 RAM 活动值
 * 三者都回 CONFIG_*_RESPONSE，payload 形状相同，所以上位机只有一套解析。
 *
 * 槽位顺序是协议的一部分。增删参数要同时改三处：本文件枚举、ConfigService 的默认值表、
 * 上位机 protocol.py 的名字表——和消息号一样的纪律，没有代码生成兜底。
 *
 * 参数只存在于 RAM：设备端不做任何参数 Flash 写入，复位即回到源码默认值。
 */
typedef enum
{
    PROTO_PARAM_HOST_FRAME_TIMEOUT_MS  = 0,   /* 残帧超时（毫秒） */
    PROTO_PARAM_UART_TX_SUBMIT_WAIT_MS = 1,   /* 发送队列满时的提交等待（毫秒） */
    PROTO_PARAM_ESC_TIMEOUT_MS         = 2,   /* CAN 命令失联判定（毫秒） */
    PROTO_PARAM_ESC_PULSE_MIN_US       = 3,   /* 反转满量程脉宽（µs） */
    PROTO_PARAM_ESC_PULSE_ZERO_US      = 4,   /* 零油门/安全脉宽（µs） */
    PROTO_PARAM_ESC_PULSE_MAX_US       = 5,   /* 正转满量程脉宽（µs） */
    PROTO_PARAM_COUNT                  = 6
} ProtoParamId_e;

/* 默认值与合法区间：固件校验和上位机项目自检共用同一组数字，避免两处各写一份。 */
#define PROTO_HOST_FRAME_TIMEOUT_DEFAULT_MS  2000u
#define PROTO_HOST_FRAME_TIMEOUT_MIN_MS       100u
#define PROTO_HOST_FRAME_TIMEOUT_MAX_MS     60000u
#define PROTO_UART_TX_WAIT_DEFAULT_MS          10u
#define PROTO_UART_TX_WAIT_MIN_MS               0u
#define PROTO_UART_TX_WAIT_MAX_MS             100u
#define PROTO_ESC_TIMEOUT_DEFAULT_MS          100u   /* 比电调自带的 200 ms 更早介入：丢命令 100 ms 就回零油门 */
#define PROTO_ESC_TIMEOUT_MIN_MS               20u
#define PROTO_ESC_TIMEOUT_MAX_MS             2000u
#define PROTO_ESC_PULSE_MIN_DEFAULT_US       1000u
#define PROTO_ESC_PULSE_MIN_MIN_US           1000u
#define PROTO_ESC_PULSE_MIN_MAX_US           1500u
#define PROTO_ESC_PULSE_ZERO_DEFAULT_US      1500u
#define PROTO_ESC_PULSE_ZERO_MIN_US          1000u
#define PROTO_ESC_PULSE_ZERO_MAX_US          2000u
#define PROTO_ESC_PULSE_MAX_DEFAULT_US       2000u
#define PROTO_ESC_PULSE_MAX_MIN_US           1500u
#define PROTO_ESC_PULSE_MAX_MAX_US           2000u

#define PROTO_CONFIG_WHICH_ACTIVE   0u
#define PROTO_CONFIG_WHICH_DEFAULTS 1u

/* CONFIG_READ 请求：+0 u8 which、+1 保留 3B（固定写 0） */
#define PROTO_CONFIG_READ_BYTES 4u

typedef struct
{
    uint8_t which;   /* PROTO_CONFIG_WHICH_* */
} ProtoConfigRead_t;

/* CONFIG_WRITE 请求：+0 u8 count、+1 保留 3B、+4 u32 values[count]
 * count 必须等于 PROTO_PARAM_COUNT：这是"完整候选校验"，不接受只改其中一项。 */
#define PROTO_CONFIG_WRITE_BYTES (4u + 4u * (uint16_t)PROTO_PARAM_COUNT)

typedef struct
{
    uint8_t  count;
    uint32_t values[PROTO_PARAM_COUNT];
} ProtoConfigWrite_t;

/* 快照响应（READ / WRITE / RESET 共用）：
 *   +0 u32 revision（活动值的修改次数，复位后从 0 开始）
 *   +4 u8  dirty（活动值是否与源码默认值不同）
 *   +5 u8  which（本次回的是活动值还是默认值）
 *   +6 u8  count
 *   +7 u8  保留，固定 0
 *   +8 u32 values[count] */
#define PROTO_CONFIG_SNAPSHOT_BYTES (8u + 4u * (uint16_t)PROTO_PARAM_COUNT)

typedef struct
{
    uint32_t revision;
    uint8_t  dirty;
    uint8_t  which;
    uint8_t  count;
    uint32_t values[PROTO_PARAM_COUNT];
} ProtoConfigSnapshot_t;

/* 显式写成小端字节；参数为空或容量不足返回 0。 */
uint16_t ProtoConfig_EncodeReadRequest(uint8_t *payload, uint16_t capacity,
                                       const ProtoConfigRead_t *message);
uint16_t ProtoConfig_EncodeWriteRequest(uint8_t *payload, uint16_t capacity,
                                        const ProtoConfigWrite_t *message);
uint16_t ProtoConfig_EncodeSnapshot(uint8_t *payload, uint16_t capacity,
                                    const ProtoConfigSnapshot_t *message);

/* 解析写入请求。长度或 count 不符时返回 0，调用方据此回 ERR_LENGTH。 */
int ProtoConfig_DecodeWriteRequest(const uint8_t *payload, uint16_t length,
                                   ProtoConfigWrite_t *message);

#endif /* SHARED_PROTOCOL_TUNING_MESSAGES_H */
