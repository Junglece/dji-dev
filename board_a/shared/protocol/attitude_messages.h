#ifndef SHARED_PROTOCOL_ATTITUDE_MESSAGES_H
#define SHARED_PROTOCOL_ATTITUDE_MESSAGES_H

#include <stdint.h>

/* 姿态读回消息（P7.3）：
 *   ATTITUDE_QUERY(0x45) 主机 -> APP：op=0 读一帧姿态快照，op=2 跑估计器自检。
 * 为什么**另开 0x45** 而不是像《02 §7》原计划那样追加到 0x44 后面：
 * 0x44 的快照已经是 108 B，载荷上限是 110 B（TX 队列项 128 - 16 帧头 - 2 CRC），
 * 再追加四元数+欧拉会直接超预算；而姿态是"算出来的状态"，不是"读回来的样本"，
 * 与 0x44 分成两个消息语义也更干净。这一偏离记在实施记录里。
 * 浮点仍是 IEEE-754 binary32 小端。 */
#define PROTO_ATTITUDE_OP_READ     0u
#define PROTO_ATTITUDE_OP_SELFTEST 2u   /* 会阻塞链路数毫秒，只给台架用 */

#define PROTO_ATTITUDE_QUERY_BYTES 4u   /* u8 op + 保留 3B */

/* +0  f32 quat_wxyz[4]      body -> world
 * +16 f32 euler_rad[3]      roll, pitch, yaw（yaw 无绝对基准）
 * +28 u32 sample_ts_us      本帧姿态对应的陀螺采样时刻
 * +32 u32 age_us            查询时刻 - 采样时刻（设备侧算，避免两边时钟不同源）
 * +36 u32 hard_resets       硬复位次数
 * +40 u32 updates           喂进估计器的帧数
 * +44 u32 coalesced         被通知合并掉的样本数
 * +48 u8 estimator  +49 u8 flags  +50 u8 aligned  +51 u8 reserved=0 */
#define PROTO_ATTITUDE_SNAPSHOT_BYTES 52u

/* op=2：u32 check_mask（BIT0..BIT6 对应七条单元测试判据）+ u32 hard_resets + u32 updates
 * + u32 reserved + f32 quat_a[4] + f32 quat_b[4]
 * 后两个是自检⑦"同输入两次运行"的两次结果：相机在这里就能逐位对比，
 * 而不是只知道"不相等"却看不到差在哪。 */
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
