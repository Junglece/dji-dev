#include "esc_messages.h"

/* 长度断言：改宏忘了改这里会编译报错（负数数组）。 */
typedef char EscMessages_BenchSizeCheck[(PROTO_ESC_BENCH_BYTES == 16u) ? 1 : -1];
typedef char EscMessages_SnapshotSizeCheck[(PROTO_ESC_SNAPSHOT_BYTES == 56u) ? 1 : -1];

static void EscMessages_PutU16(uint8_t *out, uint16_t value)
{
    out[0] = (uint8_t)(value & 0xFFu);
    out[1] = (uint8_t)((value >> 8) & 0xFFu);
}

static uint16_t EscMessages_GetU16(const uint8_t *in)
{
    return (uint16_t)((uint16_t)in[0] | ((uint16_t)in[1] << 8));
}

static void EscMessages_PutU32(uint8_t *out, uint32_t value)
{
    out[0] = (uint8_t)(value & 0xFFu);
    out[1] = (uint8_t)((value >> 8) & 0xFFu);
    out[2] = (uint8_t)((value >> 16) & 0xFFu);
    out[3] = (uint8_t)((value >> 24) & 0xFFu);
}

int EscMessages_DecodeBench(const uint8_t *payload, uint16_t length, EscBenchCommand_t *out)
{
    uint8_t index;

    if ((payload == 0) || (out == 0) || (length != PROTO_ESC_BENCH_BYTES))
    {
        return 0;
    }
    for (index = 0u; index < PROTO_ESC_CHANNELS; ++index)
    {
        out->pulse_us[index] = EscMessages_GetU16(&payload[index * 2u]);
    }
    return 1;
}

uint16_t EscMessages_EncodeSnapshot(const EscStatusSnapshot_t *data, uint8_t *out, uint16_t capacity)
{
    uint8_t index;

    if ((data == 0) || (out == 0) || (capacity < PROTO_ESC_SNAPSHOT_BYTES))
    {
        return 0u;
    }
    for (index = 0u; index < PROTO_ESC_CHANNELS; ++index)
    {
        EscMessages_PutU16(&out[index * 2u], data->target_us[index]);
    }
    for (index = 0u; index < PROTO_ESC_CHANNELS; ++index)
    {
        EscMessages_PutU16(&out[16u + (index * 2u)], data->actual_us[index]);
    }
    EscMessages_PutU32(&out[32], data->last_rx_timestamp_us);
    EscMessages_PutU32(&out[36], data->frames_ok);
    EscMessages_PutU32(&out[40], data->frames_rejected);
    EscMessages_PutU32(&out[44], data->timeout_events);
    EscMessages_PutU32(&out[48], data->clamp_count);
    out[52] = data->online;
    out[53] = data->phase;
    out[54] = 0u;
    out[55] = 0u;
    return PROTO_ESC_SNAPSHOT_BYTES;
}
