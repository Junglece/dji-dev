/* 退役双CAN诊断的兼容编解码，不代表当前APP实现该命令。 */
#ifndef SHARED_PROTOCOL_CAN_TEST_MESSAGES_H
#define SHARED_PROTOCOL_CAN_TEST_MESSAGES_H

#include <stdint.h>

/* 已退役的0x47双CAN诊断线格式，仅为兼容性测试保留，当前APP不实现请求入口。
 * 请求8B、响应80B，整数小端；字段布局见以下结构与显式编解码。 */
#define PROTO_CAN_TEST_REQUEST_BYTES 8u
#define PROTO_CAN_TEST_SNAPSHOT_BYTES 80u
#define PROTO_CAN_TEST_OP_READ 0u
#define PROTO_CAN_TEST_OP_START 1u

#define PROTO_CAN_TEST_IDLE 0u
#define PROTO_CAN_TEST_PENDING 1u
#define PROTO_CAN_TEST_PASS 2u
#define PROTO_CAN_TEST_TIMEOUT 3u
#define PROTO_CAN_TEST_REJECTED 4u

typedef struct
{
    uint32_t rx_hits;
    uint32_t tx_sent;
    uint32_t errors;
    uint32_t rx_overrun;
    uint32_t slot_full;
    uint32_t start_failures;
    uint8_t started;
    uint8_t tec;
    uint8_t rec;
    uint8_t lec;
    uint8_t bus_off;
    uint8_t error_passive;
    uint8_t error_warning;
    uint8_t reserved;
} ProtoCanTestBus_t;

typedef struct
{
    uint32_t state;
    uint32_t token;
    uint32_t sequence;
    uint32_t elapsed_us;
    ProtoCanTestBus_t bus[2];
} ProtoCanTestSnapshot_t;

int ProtoCanTest_DecodeRequest(const uint8_t *payload, uint16_t length,
                               uint8_t *op, uint32_t *token);
uint16_t ProtoCanTest_EncodeSnapshot(uint8_t *payload, uint16_t capacity,
                                     const ProtoCanTestSnapshot_t *snapshot);

#endif /* SHARED_PROTOCOL_CAN_TEST_MESSAGES_H */
