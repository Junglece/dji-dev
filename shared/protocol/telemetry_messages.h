/* 退役固定电机流的兼容线格式。 */
#ifndef SHARED_PROTOCOL_TELEMETRY_MESSAGES_H
#define SHARED_PROTOCOL_TELEMETRY_MESSAGES_H

#include <stdint.h>

/* 已退役的0x51固定电机流，仅保留8B请求和14B样本编解码；当前APP不实现该入口。
 * 当前遥测使用0x4B，由板端目录选择变量，不使用旧命令续期窗口。 */
#define PROTO_TELEMETRY_REQUEST_BYTES 8u
#define PROTO_TELEMETRY_SAMPLE_BYTES  14u

#define PROTO_TELEMETRY_OP_STOP  0u
#define PROTO_TELEMETRY_OP_START 1u

#define PROTO_TELEMETRY_FLAG_OUTPUT_ALLOWED 0x01u
#define PROTO_TELEMETRY_FLAG_NONZERO        0x02u
#define PROTO_TELEMETRY_FLAG_SATURATED      0x04u
#define PROTO_TELEMETRY_FLAG_WINDOW_LOST    0x08u

typedef struct
{
    uint16_t dt_us;
    uint16_t angle_counts;
    int16_t  speed_rpm;
    int16_t  output_raw;
    int16_t  setpoint_rpm;
    int16_t  pos_err_counts;
    uint8_t  loop_mode;
    uint8_t  flags;
} ProtoTelemetrySample_t;

uint16_t ProtoTelemetry_EncodeRequest(uint8_t *payload, uint16_t capacity,
                                      uint8_t op, uint8_t slot,
                                      uint16_t duration_ms, uint16_t decim);
int      ProtoTelemetry_DecodeRequest(const uint8_t *payload, uint16_t length,
                                      uint8_t *op, uint8_t *slot,
                                      uint16_t *duration_ms, uint16_t *decim);
uint16_t ProtoTelemetry_EncodeSample(uint8_t *payload, uint16_t capacity,
                                     const ProtoTelemetrySample_t *sample);

#endif /* SHARED_PROTOCOL_TELEMETRY_MESSAGES_H */
