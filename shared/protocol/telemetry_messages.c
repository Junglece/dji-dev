/* 退役固定电机流的兼容线格式。 */
#include "telemetry_messages.h"

#include <string.h>

typedef char ProtoTelemetry_SampleSizeCheck
    [(sizeof(ProtoTelemetrySample_t) == PROTO_TELEMETRY_SAMPLE_BYTES) ? 1 : -1];

/* 按固定布局写入本消息字段，缓冲区和结果由调用者提供。 */
static void ProtoTelemetry_PutU16(uint8_t *out, uint16_t value)
{
    out[0] = (uint8_t)(value & 0xFFu);
    out[1] = (uint8_t)((value >> 8) & 0xFFu);
}

/* 显式小端编码本消息字段，缓冲区和结果由调用者提供。 */
uint16_t ProtoTelemetry_EncodeRequest(uint8_t *payload, uint16_t capacity,
                                      uint8_t op, uint8_t slot,
                                      uint16_t duration_ms, uint16_t decim)
{
    if ((payload == 0) || (capacity < PROTO_TELEMETRY_REQUEST_BYTES))
    {
        return 0u;
    }
    payload[0] = op;
    payload[1] = slot;
    ProtoTelemetry_PutU16(&payload[2], duration_ms);
    ProtoTelemetry_PutU16(&payload[4], decim);
    ProtoTelemetry_PutU16(&payload[6], 0u);
    return PROTO_TELEMETRY_REQUEST_BYTES;
}

/* 解码并校验本消息字段，缓冲区和结果由调用者提供。 */
int ProtoTelemetry_DecodeRequest(const uint8_t *payload, uint16_t length,
                                 uint8_t *op, uint8_t *slot,
                                 uint16_t *duration_ms, uint16_t *decim)
{
    if ((payload == 0) || (op == 0) || (slot == 0) || (duration_ms == 0) || (decim == 0) ||
        (length != PROTO_TELEMETRY_REQUEST_BYTES))
    {
        return 0;
    }
    *op          = payload[0];
    *slot        = payload[1];
    *duration_ms = (uint16_t)((uint16_t)payload[2] | ((uint16_t)payload[3] << 8));
    *decim       = (uint16_t)((uint16_t)payload[4] | ((uint16_t)payload[5] << 8));
    if ((*op != PROTO_TELEMETRY_OP_STOP) && (*op != PROTO_TELEMETRY_OP_START))
    {
        return 0;
    }
    if ((*slot < 1u) || (*slot > 8u))
    {
        return 0;
    }
    if ((*op == PROTO_TELEMETRY_OP_START) && (*decim < 1u))
    {
        return 0;
    }
    return 1;
}

/* 显式小端编码本消息字段，缓冲区和结果由调用者提供。 */
uint16_t ProtoTelemetry_EncodeSample(uint8_t *payload, uint16_t capacity,
                                     const ProtoTelemetrySample_t *sample)
{
    if ((payload == 0) || (sample == 0) || (capacity < PROTO_TELEMETRY_SAMPLE_BYTES))
    {
        return 0u;
    }
    ProtoTelemetry_PutU16(&payload[0], sample->dt_us);
    ProtoTelemetry_PutU16(&payload[2], sample->angle_counts);
    ProtoTelemetry_PutU16(&payload[4], (uint16_t)sample->speed_rpm);
    ProtoTelemetry_PutU16(&payload[6], (uint16_t)sample->output_raw);
    ProtoTelemetry_PutU16(&payload[8], (uint16_t)sample->setpoint_rpm);
    ProtoTelemetry_PutU16(&payload[10], (uint16_t)sample->pos_err_counts);
    payload[12] = sample->loop_mode;
    payload[13] = sample->flags;
    return PROTO_TELEMETRY_SAMPLE_BYTES;
}
