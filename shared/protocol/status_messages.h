/* 只读状态聚合的固定84B线格式。 */
#ifndef SHARED_PROTOCOL_STATUS_MESSAGES_H
#define SHARED_PROTOCOL_STATUS_MESSAGES_H

#include <stdint.h>

/* 状态只读聚合视图：字段来自模块公开快照，不修改控制量。
 * 线格式固定84B、小端、显式序列化；phase是APP阶段编号，非Bootloader升级阶段。
 * 字段偏移与长度见ProtoStatus_EncodeSnapshot，不发送裸结构体。 */
#define PROTO_STATUS_SNAPSHOT_BYTES 84u

/* 栈水位槽位顺序，两端共用；下位机只填自己创建的任务。
 * 顺序是协议的一部分：改动等于改线格式。 */
typedef enum
{
    PROTO_TASK_SLOT_CAN2_PARSER = 0, /* 保留槽位；当前APP无Parser任务，填0。 */
    PROTO_TASK_SLOT_CAN_TX      = 1,
    PROTO_TASK_SLOT_UART_RX     = 2,
    PROTO_TASK_SLOT_UART_TX     = 3,
    PROTO_TASK_SLOT_COUNT       = 4
} ProtoTaskSlot_e;

typedef struct
{
    uint32_t uptime_ms;
    uint8_t  phase;
    uint8_t  control_output_allowed;   /* 0/1 */
    uint8_t  lifecycle_valid;          /* 最近一次 APP阶段快照 读取是否成功 */
    uint8_t  reserved;                 /* 固定 0 */

    uint32_t tick_periods_run;
    uint32_t tick_missed_periods;
    uint32_t tick_max_exec_us;
    uint32_t tick_max_release_latency_us;

    uint32_t rx_bytes;
    uint32_t rx_lost_bytes;
    uint32_t frames_ok;
    uint32_t crc_errors;
    uint32_t length_errors;
    uint32_t frame_timeouts;
    uint32_t unknown_msg_id;
    uint32_t tx_sent;
    uint32_t tx_dropped;

    uint32_t can2_rx_frames;
    uint32_t can2_tx_sent;
    uint32_t can2_rx_overrun;

    uint8_t  stack_free_count;         /* 不得超过 PROTO_TASK_SLOT_COUNT */
    uint8_t  stack_reserved[3];        /* 固定 0 */
    uint16_t stack_free_words[PROTO_TASK_SLOT_COUNT];
} ProtoStatusSnapshot_t;

/* 显式写成小端字节；参数为空或容量不足返回 0。 */
uint16_t ProtoStatus_EncodeSnapshot(uint8_t *payload, uint16_t capacity,
                                    const ProtoStatusSnapshot_t *message);

#endif /* SHARED_PROTOCOL_STATUS_MESSAGES_H */
