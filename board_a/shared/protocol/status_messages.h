#ifndef SHARED_PROTOCOL_STATUS_MESSAGES_H
#define SHARED_PROTOCOL_STATUS_MESSAGES_H

#include <stdint.h>

/* STATUS_QUERY(0x40) 响应的状态快照：一份只读的设备运行与通信健康切片。
 *
 * 演化规则：字段只追加、不改变已发布字段的含义与顺序；解码方按 payload 长度判断
 * 有哪些字段。不引入 TLV、反射或版本协商（ADR-013）。
 *
 * 设备侧是**聚合视图**：只读各模块既有的只读诊断出口与 SystemLifecycleBB，
 * 不反向依赖、不写任何控制量（ADR-012 的诊断只观察）。
 *
 * 字节布局（小端，显式写字节，不发送 C 结构体）：
 *   +0  u32 uptime_ms
 *   +4  u8  phase（SystemPhase_e）  +5 u8 control_output_allowed  +6 u8 lifecycle_valid  +7 u8 reserved=0
 *   +8  u32 tick_periods_run          +12 u32 tick_missed_periods
 *   +16 u32 tick_max_exec_us          +20 u32 tick_max_release_latency_us
 *   +24 u32 rx_bytes                  +28 u32 rx_lost_bytes
 *   +32 u32 frames_ok                 +36 u32 crc_errors
 *   +40 u32 length_errors             +44 u32 frame_timeouts
 *   +48 u32 unknown_msg_id            +52 u32 tx_sent
 *   +56 u32 tx_dropped
 *   +60 u32 can2_rx_frames            +64 u32 can2_tx_sent
 *   +68 u32 can2_rx_overrun
 *   +72 u8  stack_free_count          +73 u8 reserved[3]=0
 *   +76 u16 stack_free_words[stack_free_count]（单位：word，顺序见 ProtoTaskSlot_e）
 */
#define PROTO_STATUS_SNAPSHOT_BYTES 84u

/* 栈水位槽位顺序，两端共用；下位机只填自己创建的任务。
 * 顺序是协议的一部分：改动等于改线格式。 */
typedef enum
{
    PROTO_TASK_SLOT_CAN2_PARSER = 0,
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
    uint8_t  lifecycle_valid;          /* 最近一次 SystemLifecycleBB 读取是否成功 */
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
