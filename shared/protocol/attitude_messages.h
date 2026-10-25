/* 姿态消息的固定小端值容器与编解码。 */
#ifndef SHARED_PROTOCOL_ATTITUDE_MESSAGES_H
#define SHARED_PROTOCOL_ATTITUDE_MESSAGES_H

#include <stdint.h>

/* ATTITUDE_QUERY(0x45)：op=0读取BMI088结果队列中的姿态。
 * IEEE-754 binary32，小端；与0x44拆帧以符合UART单帧预算。 */
#define PROTO_ATTITUDE_OP_READ     0u
#define PROTO_ATTITUDE_OP_SELFTEST 2u   /* 保留号；当前APP返回ERR_PARAM。 */

#define PROTO_ATTITUDE_QUERY_BYTES 4u   /* u8 op + 保留 3B */

/* +0  f32 quat_wxyz[4]      body -> world
 * +16 f32 euler_rad[3]      roll, pitch, yaw（yaw 无绝对基准）
 * +28 u32 sample_ts_us      本轮解算完成时刻
 * +32 u32 age_us            查询时刻 - 解算完成时刻（设备侧算，避免两边时钟不同源）
 * +36 u32 hard_resets       硬复位次数
 * +40 u32 updates           完整设备结果发布数
 * +44 u32 coalesced         gyro DRDY合并后跳过的轮次数
 * +48 u8 estimator  +49 u8 flags  +50 u8 aligned  +51 u8 reserved=0 */
#define PROTO_ATTITUDE_SNAPSHOT_BYTES 52u

/* 保留的自检线布局，不注册到正常APP。 */
#define PROTO_ATTITUDE_SELFTEST_BYTES 48u

typedef struct
{
    float    quat_wxyz[4];
    float    euler_rad[3];
    uint32_t sample_ts_us;
    uint32_t age_us;
    uint32_t hard_resets;
    uint32_t updates;
    uint32_t coalesced;
    uint8_t  estimator;
    uint8_t  flags;
    uint8_t  aligned;
    uint8_t  reserved;
} ProtoAttitudeSnapshot_t;

typedef struct
{
    uint32_t check_mask;
    uint32_t hard_resets;
    uint32_t updates;
    uint32_t reserved;
    float    quat_a[4];
    float    quat_b[4];
} ProtoAttitudeSelfTest_t;

uint16_t ProtoAttitude_EncodeRequest(uint8_t *payload, uint16_t capacity, uint8_t op);
uint16_t ProtoAttitude_EncodeSnapshot(uint8_t *payload, uint16_t capacity,
                                      const ProtoAttitudeSnapshot_t *message);
uint16_t ProtoAttitude_EncodeSelfTest(uint8_t *payload, uint16_t capacity,
                                      const ProtoAttitudeSelfTest_t *message);
int ProtoAttitude_DecodeRequest(const uint8_t *payload, uint16_t length, uint8_t *op);

#endif /* SHARED_PROTOCOL_ATTITUDE_MESSAGES_H */
