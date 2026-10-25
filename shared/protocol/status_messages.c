/* 只读状态聚合的固定84B线格式。 */
#include "status_messages.h"

#include "bytes.h"

/* payload 是按偏移显式写的，所以结构体只用于"填字段"，不允许有隐式填充：
 * 一旦有人在中间插入字段，长度会和 PROTO_STATUS_SNAPSHOT_BYTES 不一致，这里直接编译失败。 */
typedef char ProtoStatus_SnapshotSizeCheck
    [(sizeof(ProtoStatusSnapshot_t) == PROTO_STATUS_SNAPSHOT_BYTES) ? 1 : -1];

/* 显式小端编码本消息字段，缓冲区和结果由调用者提供。 */
uint16_t ProtoStatus_EncodeSnapshot(uint8_t *payload, uint16_t capacity,
                                    const ProtoStatusSnapshot_t *message)
{
    uint8_t count;
    uint8_t index;

    if ((payload == 0) || (message == 0) ||
        (capacity < PROTO_STATUS_SNAPSHOT_BYTES))
    {
        return 0u;
    }

    count = message->stack_free_count;
    if (count > (uint8_t)PROTO_TASK_SLOT_COUNT)
    {
        count = (uint8_t)PROTO_TASK_SLOT_COUNT;
    }

    Bytes_PutU32(&payload[0], message->uptime_ms);
    payload[4] = message->phase;
    payload[5] = message->control_output_allowed;
    payload[6] = message->lifecycle_valid;
    payload[7] = message->reserved;

    Bytes_PutU32(&payload[8], message->tick_periods_run);
    Bytes_PutU32(&payload[12], message->tick_missed_periods);
    Bytes_PutU32(&payload[16], message->tick_max_exec_us);
    Bytes_PutU32(&payload[20], message->tick_max_release_latency_us);

    Bytes_PutU32(&payload[24], message->rx_bytes);
    Bytes_PutU32(&payload[28], message->rx_lost_bytes);
    Bytes_PutU32(&payload[32], message->frames_ok);
    Bytes_PutU32(&payload[36], message->crc_errors);
    Bytes_PutU32(&payload[40], message->length_errors);
    Bytes_PutU32(&payload[44], message->frame_timeouts);
    Bytes_PutU32(&payload[48], message->unknown_msg_id);
    Bytes_PutU32(&payload[52], message->tx_sent);
    Bytes_PutU32(&payload[56], message->tx_dropped);

    Bytes_PutU32(&payload[60], message->can2_rx_frames);
    Bytes_PutU32(&payload[64], message->can2_tx_sent);
    Bytes_PutU32(&payload[68], message->can2_rx_overrun);

    payload[72] = count;
    payload[73] = message->stack_reserved[0];
    payload[74] = message->stack_reserved[1];
    payload[75] = message->stack_reserved[2];
    for (index = 0u; index < (uint8_t)PROTO_TASK_SLOT_COUNT; ++index)
    {
        Bytes_PutU16(&payload[76 + (uint16_t)index * 2u],
                     (index < count) ? message->stack_free_words[index] : 0u);
    }

    return PROTO_STATUS_SNAPSHOT_BYTES;
}
