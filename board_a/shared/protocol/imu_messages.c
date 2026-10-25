#include "imu_messages.h"

#include <string.h>

#define PROTO_IMU_OP_MAX PROTO_IMU_OP_MONITOR

/* 世界约定：IEEE-754 binary32、小端存储（ARMCC 与 x86 都是这样存 float，
 * 上位机用 struct '<f' 解析）。放在本文件里而不是共享 bytes.h：
 * 目前只有 IMU 消息需要浮点，等第二个模块需要时再上提。 */
static void ProtoImu_PutF32(uint8_t *out, float value)
{
    (void)memcpy(out, &value, sizeof(value));
}

static void ProtoImu_PutU32(uint8_t *out, uint32_t value)
{
    out[0] = (uint8_t)(value & 0xFFu);
    out[1] = (uint8_t)((value >> 8) & 0xFFu);
    out[2] = (uint8_t)((value >> 16) & 0xFFu);
    out[3] = (uint8_t)((value >> 24) & 0xFFu);
}

typedef char ProtoImu_SnapshotSizeCheck
    [(sizeof(ProtoImuSnapshot_t) == PROTO_IMU_SNAPSHOT_BYTES) ? 1 : -1];
typedef char ProtoImu_MonitorSizeCheck
    [(sizeof(ProtoImuMonitor_t) == PROTO_IMU_MONITOR_BYTES) ? 1 : -1];

uint16_t ProtoImu_EncodeRequest(uint8_t *payload, uint16_t capacity, uint8_t op)
{
    if ((payload == 0) || (capacity < PROTO_IMU_QUERY_BYTES))
    {
        return 0u;
    }
    payload[0] = op;
    payload[1] = 0u;
    payload[2] = 0u;
    payload[3] = 0u;
    return PROTO_IMU_QUERY_BYTES;
}

uint16_t ProtoImu_EncodeSnapshot(uint8_t *payload, uint16_t capacity,
                                  const ProtoImuSnapshot_t *message)
{
    if ((payload == 0) || (message == 0) || (capacity < PROTO_IMU_SNAPSHOT_BYTES))
    {
        return 0u;
    }

    /* ---- 陀螺（偏移 0..55，与 P7.1 逐字节一致） ---- */
    ProtoImu_PutF32(&payload[0], message->gyro_rad_s[0]);
    ProtoImu_PutF32(&payload[4], message->gyro_rad_s[1]);
    ProtoImu_PutF32(&payload[8], message->gyro_rad_s[2]);
    ProtoImu_PutF32(&payload[12], message->gyro_bias_rad_s[0]);
    ProtoImu_PutF32(&payload[16], message->gyro_bias_rad_s[1]);
    ProtoImu_PutF32(&payload[20], message->gyro_bias_rad_s[2]);

    ProtoImu_PutU32(&payload[24], message->sample_timestamp_us);
    ProtoImu_PutU32(&payload[28], message->sample_interval_us);
    ProtoImu_PutU32(&payload[32], message->drdy_isr_count);
    ProtoImu_PutU32(&payload[36], message->sample_count);
    ProtoImu_PutU32(&payload[40], message->read_failures);
    ProtoImu_PutU32(&payload[44], message->missed_count);
    ProtoImu_PutU32(&payload[48], message->notifications);

    payload[52] = message->calibrated;
    payload[53] = message->chip_ok;
    payload[54] = message->last_chip_id;
    payload[55] = message->calibration_state;

    /* ---- 加速度计与温度（偏移 56..107，P7.2 追加） ---- */
    ProtoImu_PutF32(&payload[56], message->acc_mps2[0]);
    ProtoImu_PutF32(&payload[60], message->acc_mps2[1]);
    ProtoImu_PutF32(&payload[64], message->acc_mps2[2]);

    ProtoImu_PutU32(&payload[68], message->acc_timestamp_us);
    ProtoImu_PutU32(&payload[72], message->acc_interval_us);
    ProtoImu_PutU32(&payload[76], message->acc_drdy_isr_count);
    ProtoImu_PutU32(&payload[80], message->acc_sample_count);
    ProtoImu_PutU32(&payload[84], message->acc_missed_count);
    ProtoImu_PutU32(&payload[88], message->acc_read_failures);

    ProtoImu_PutF32(&payload[92], message->temperature_c);
    ProtoImu_PutU32(&payload[96], message->temperature_samples);
    ProtoImu_PutU32(&payload[100], message->temperature_read_failures);

    payload[104] = message->accel_chip_ok;
    payload[105] = message->accel_last_chip_id;
    payload[106] = message->acc_valid;
    payload[107] = message->temperature_valid;

    return PROTO_IMU_SNAPSHOT_BYTES;
}

uint16_t ProtoImu_EncodeMonitor(uint8_t *payload, uint16_t capacity,
                                 const ProtoImuMonitor_t *message)
{
    if ((payload == 0) || (message == 0) || (capacity < PROTO_IMU_MONITOR_BYTES))
    {
        return 0u;
    }

    payload[0] = (uint8_t)(message->imu_task_stack_free_words & 0xFFu);
    payload[1] = (uint8_t)((message->imu_task_stack_free_words >> 8) & 0xFFu);
    payload[2] = (uint8_t)(message->gyro_exec_us_max & 0xFFu);
    payload[3] = (uint8_t)((message->gyro_exec_us_max >> 8) & 0xFFu);
    payload[4] = (uint8_t)(message->accel_exec_us_max & 0xFFu);
    payload[5] = (uint8_t)((message->accel_exec_us_max >> 8) & 0xFFu);
    payload[6] = 0u;
    payload[7] = 0u;
    ProtoImu_PutU32(&payload[8], message->exec_sample_count);
    payload[12] = (uint8_t)(message->gyro_exec_us_p50 & 0xFFu);
    payload[13] = (uint8_t)((message->gyro_exec_us_p50 >> 8) & 0xFFu);
    payload[14] = (uint8_t)(message->gyro_exec_us_p95 & 0xFFu);
    payload[15] = (uint8_t)((message->gyro_exec_us_p95 >> 8) & 0xFFu);
    payload[16] = (uint8_t)(message->accel_exec_us_p50 & 0xFFu);
    payload[17] = (uint8_t)((message->accel_exec_us_p50 >> 8) & 0xFFu);
    payload[18] = (uint8_t)(message->accel_exec_us_p95 & 0xFFu);
    payload[19] = (uint8_t)((message->accel_exec_us_p95 >> 8) & 0xFFu);
    ProtoImu_PutU32(&payload[20], 0u);

    return PROTO_IMU_MONITOR_BYTES;
}

int ProtoImu_DecodeRequest(const uint8_t *payload, uint16_t length, uint8_t *op)
{
    if ((payload == 0) || (op == 0) || (length != PROTO_IMU_QUERY_BYTES))
    {
        return 0;
    }
    if (payload[0] > PROTO_IMU_OP_MAX)
    {
        return 0;
    }
    *op = payload[0];
    return 1;
}
