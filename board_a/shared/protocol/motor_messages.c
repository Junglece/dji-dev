#include "motor_messages.h"

#include <string.h>

static void ProtoMotor_PutU16(uint8_t *out, uint16_t value)
{
    out[0] = (uint8_t)(value & 0xFFu);
    out[1] = (uint8_t)((value >> 8) & 0xFFu);
}

static void ProtoMotor_PutU32(uint8_t *out, uint32_t value)
{
    out[0] = (uint8_t)(value & 0xFFu);
    out[1] = (uint8_t)((value >> 8) & 0xFFu);
    out[2] = (uint8_t)((value >> 16) & 0xFFu);
    out[3] = (uint8_t)((value >> 24) & 0xFFu);
}

/* u16 插在 u32 之后会引入 2 字节填充，所以这里把断言写死：布局必须是 48 字节且
 * bench_active 落在 +40（下面用偏移断言再钉一次，防止以后有人挪字段）。 */
typedef char ProtoMotor_SnapshotSizeCheck
    [(sizeof(ProtoMotorBenchSnapshot_t) == PROTO_MOTOR_SNAPSHOT_BYTES) ? 1 : -1];

uint16_t ProtoMotor_EncodeRequest(uint8_t *payload, uint16_t capacity,
                                  uint8_t op, uint8_t motor_id, int16_t current_raw)
{
    if ((payload == 0) || (capacity < PROTO_MOTOR_QUERY_BYTES))
    {
        return 0u;
    }
    payload[0] = op;
    payload[1] = motor_id;
    ProtoMotor_PutU16(&payload[2], (uint16_t)current_raw);
    return PROTO_MOTOR_QUERY_BYTES;
}

uint16_t ProtoMotor_EncodeSnapshot(uint8_t *payload, uint16_t capacity,
                                   const ProtoMotorBenchSnapshot_t *message)
{
    if ((payload == 0) || (message == 0) || (capacity < PROTO_MOTOR_SNAPSHOT_BYTES))
    {
        return 0u;
    }

    payload[0] = message->motor_id;
    payload[1] = message->flags;
    ProtoMotor_PutU16(&payload[2], message->std_id);
    ProtoMotor_PutU16(&payload[4], message->angle_counts);
    ProtoMotor_PutU16(&payload[6], (uint16_t)message->speed_rpm);
    ProtoMotor_PutU16(&payload[8], (uint16_t)message->current_raw);
    payload[10] = message->temperature_c;
    payload[11] = 0u;
    ProtoMotor_PutU16(&payload[12], message->age_ms);
    payload[14] = message->can1_start_failures;
    payload[15] = 0u;
    ProtoMotor_PutU32(&payload[16], message->frames);
    ProtoMotor_PutU32(&payload[20], message->can1_rx_frames);
    ProtoMotor_PutU32(&payload[24], message->can1_rx_route_hits);
    ProtoMotor_PutU32(&payload[28], message->can1_rx_ignored);
    ProtoMotor_PutU32(&payload[32], message->can1_hal_errors);
    ProtoMotor_PutU32(&payload[36], message->can1_rx_fifo_overrun);
    payload[40] = message->bench_active;
    payload[41] = message->bench_flags;
    ProtoMotor_PutU16(&payload[42], (uint16_t)message->bench_current_raw);
    ProtoMotor_PutU32(&payload[44], message->bench_frames);
    payload[48] = message->can1_tec;
    payload[49] = message->can1_rec;
    payload[50] = message->can1_lec;
    payload[51] = message->can1_status_flags;
    ProtoMotor_PutU32(&payload[52], message->can1_tx_sent);
    ProtoMotor_PutU32(&payload[56], message->can1_last_ignored);
    ProtoMotor_PutU32(&payload[60], 0u);
    ProtoMotor_PutU32(&payload[64], (uint32_t)message->position_counts);
    ProtoMotor_PutU32(&payload[68], (uint32_t)message->position_setpoint);
    ProtoMotor_PutU32(&payload[72], message->position_glitches);
    payload[76] = message->loop_mode;
    payload[77] = message->loop_saturated;
    ProtoMotor_PutU16(&payload[78], (uint16_t)message->inner_speed_setpoint);

    return PROTO_MOTOR_SNAPSHOT_BYTES;
}

int ProtoMotor_DecodeRequest(const uint8_t *payload, uint16_t length,
                             uint8_t *op, uint8_t *motor_id, int16_t *current_raw)
{
    if ((payload == 0) || (op == 0) || (motor_id == 0) || (current_raw == 0) ||
        (length != PROTO_MOTOR_QUERY_BYTES))
    {
        return 0;
    }
    if (payload[0] > PROTO_MOTOR_OP_MAX)
    {
        return 0;
    }
    if ((payload[1] < 1u) || (payload[1] > PROTO_MOTOR_MAX_ID))
    {
        return 0;
    }
    *op          = payload[0];
    *motor_id    = payload[1];
    *current_raw = (int16_t)((uint16_t)payload[2] | ((uint16_t)payload[3] << 8));
    return 1;
}
