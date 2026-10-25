/* 退役双CAN诊断的兼容编解码，不代表当前APP实现该命令。 */
#include "can_test_messages.h"

#include "bytes.h"

/* 解码并校验本消息字段，缓冲区和结果由调用者提供。 */
int ProtoCanTest_DecodeRequest(const uint8_t *payload, uint16_t length,
                               uint8_t *op, uint32_t *token)
{
    if ((payload == 0) || (op == 0) || (token == 0) ||
        (length != PROTO_CAN_TEST_REQUEST_BYTES))
    {
        return 0;
    }
    if ((payload[0] > PROTO_CAN_TEST_OP_START) ||
        (payload[1] != 0u) || (payload[2] != 0u) || (payload[3] != 0u))
    {
        return 0;
    }
    *op = payload[0];
    *token = Bytes_GetU32(&payload[4]);
    return 1;
}

/* 显式小端编码本消息字段，缓冲区和结果由调用者提供。 */
uint16_t ProtoCanTest_EncodeSnapshot(uint8_t *payload, uint16_t capacity,
                                     const ProtoCanTestSnapshot_t *snapshot)
{
    uint32_t index;

    if ((payload == 0) || (snapshot == 0) || (capacity < PROTO_CAN_TEST_SNAPSHOT_BYTES))
    {
        return 0u;
    }
    Bytes_PutU32(&payload[0], snapshot->state);
    Bytes_PutU32(&payload[4], snapshot->token);
    Bytes_PutU32(&payload[8], snapshot->sequence);
    Bytes_PutU32(&payload[12], snapshot->elapsed_us);
    for (index = 0u; index < 2u; ++index)
    {
        const ProtoCanTestBus_t *bus = &snapshot->bus[index];
        uint8_t *out = &payload[16u + index * 32u];

        Bytes_PutU32(&out[0], bus->rx_hits);
        Bytes_PutU32(&out[4], bus->tx_sent);
        Bytes_PutU32(&out[8], bus->errors);
        Bytes_PutU32(&out[12], bus->rx_overrun);
        Bytes_PutU32(&out[16], bus->slot_full);
        Bytes_PutU32(&out[20], bus->start_failures);
        out[24] = bus->started;
        out[25] = bus->tec;
        out[26] = bus->rec;
        out[27] = bus->lec;
        out[28] = bus->bus_off;
        out[29] = bus->error_passive;
        out[30] = bus->error_warning;
        out[31] = 0u;
    }
    return PROTO_CAN_TEST_SNAPSHOT_BYTES;
}
