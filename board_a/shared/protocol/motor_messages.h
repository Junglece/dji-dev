#ifndef SHARED_PROTOCOL_MOTOR_MESSAGES_H
#define SHARED_PROTOCOL_MOTOR_MESSAGES_H

#include <stdint.h>

/* 电机台架入口（P6a）：
 *   MOTOR_BENCH_QUERY(0x50) 主机 -> APP
 *     op=0 只读：电机原始反馈 + CAN1 诊断计数 + 台架状态
 *     op=1 设定电流：**同时就是授权**——这一帧只换来 500ms 的命令窗口（见下）
 *     op=2 立即 STOP：清零 + 撤销窗口
 *
 * 为什么没有"进入/退出台架模式"：模式要靠人记得退出，而"需要持续刷新才继续输出"本身就是安全属性。
 * 主机若崩了、网线掉了、人切走窗口了，最坏结果只是电机再转 0.5 秒。窗口长度是固件常数，
 * 主机无法把它拉长。真正的裁决仍在 SystemService_OutputAllowed()（ADR-012 的唯一计算处）。
 *
 * 协议载荷**一律小端**（与其它消息一致）；只有 DJI 的 CAN 载荷是大端（见 dji_motor_codec.h）。
 * **不要复用 0x46**：它随 P7.4 控温一起退役。0x50-0x5F 留给电机/执行器。 */

#define PROTO_MOTOR_OP_READ        0u
#define PROTO_MOTOR_OP_SET_CURRENT 1u
#define PROTO_MOTOR_OP_STOP        2u
#define PROTO_MOTOR_OP_SET_SPEED   4u   /* 设定速度环给定（转子 rpm），同样是一次授权；
                                         * op=3 有意留空：它是上一版"租约模式"，已并入 op=1/4 */
#define PROTO_MOTOR_OP_SET_POSITION 5u  /* 设定位置环给定（转子多圈计数，i16） */
#define PROTO_MOTOR_OP_MAX         PROTO_MOTOR_OP_SET_POSITION

/* 请求（4B）：u8 op + u8 motor_id + i16 value（小端）。
 * value 的含义随 op 变：op=1 = 原始电流，op=4 = 速度环给定（转子 rpm），其余忽略。
 * 这样不额外扩帧就能加闭环——与本工程"value 随 msg_id/op 变"的既有约定一致。 */
#define PROTO_MOTOR_QUERY_BYTES    4u
#define PROTO_MOTOR_MAX_ID         8u

/* 只读响应（48B）：
 * +0  u8  motor_id
 * +1  u8  flags      BIT0 online、BIT1 can1_started、BIT2 seen（见过至少一帧）
 * +2  u16 std_id
 * +4  u16 angle_counts          转子机械角计数（0..8191，未换算）
 * +6  i16 speed_rpm             转子转速原始值
 * +8  i16 current_raw           转矩电流原始值
 * +10 u8  temperature_c
 * +11 u8  reserved=0
 * +12 u16 age_ms
 * +14 u8  can1_start_failures     CAN1 启动失败次数（HAL 配置/启动/开通知任一失败都计一次）
 * +15 u8  reserved3=0
 * +16 u32 frames                该电机累计反馈帧数
 * +20 u32 can1_rx_frames        CAN1 取走的帧数（含被丢弃）
 * +24 u32 can1_rx_route_hits    CAN1 命中 Route 的帧数
 * +28 u32 can1_rx_ignored       CAN1 未登记 ID / 非法帧
 * +32 u32 can1_hal_errors
 * +36 u32 can1_rx_fifo_overrun
 * +40 u8  bench_active          台架命令窗（含零帧保持段）是否还没结束
 * +41 u8  bench_flags           BIT0 输出许可、BIT1 命令非零、BIT2 发生过超时清零
 * +42 i16 bench_current_raw     当前命令值（已钳位）
 * +44 u32 bench_frames          已提交的 0x200 帧数（含全零帧）
 * +48 u8  can1_tec              CAN1 发送错误计数（持续增长 = 总线上没有第二个节点在 ACK）
 * +49 u8  can1_rec              接收错误计数
 * +50 u8  can1_lec              最近一次错误码（0=无错）
 * +51 u8  can1_status_flags     BIT0 bus-off、BIT1 error-passive、BIT2 error-warning
 * +52 u32 can1_tx_sent          成功交给硬件发送的帧数
 * +56 u32 can1_last_ignored     最近一帧没被任何 Route 命中的帧头：
 *                               StdId(bit0..10) | DLC(bit16..19) | IDE(bit24) | RTR(bit25)
 * +60 u32 reserved4=0
 * +64 i32 position_counts      多圈累积（转子计数，13 位单圈自己展开）
 * +68 i32 position_setpoint    位置环给定（计数）
 * +72 u32 position_glitches    多圈累积期间"物理不可能的单帧增量"次数
 * +76 u8  loop_mode            0=开环电流 1=速度环 2=位置环
 * +77 u8  loop_saturated       1 = 环输出上一次被限幅
 * +78 i16 inner_speed_setpoint 位置环串级的外环输出（内环速度给定，rpm；纯速度环模式下=给定） */
#define PROTO_MOTOR_SNAPSHOT_BYTES 80u

#define PROTO_MOTOR_FLAG_ONLINE       0x01u
#define PROTO_MOTOR_FLAG_CAN1_STARTED 0x02u
#define PROTO_MOTOR_FLAG_SEEN         0x04u

#define PROTO_MOTOR_BENCH_FLAG_OUTPUT_ALLOWED 0x01u
#define PROTO_MOTOR_BENCH_FLAG_NONZERO        0x02u
#define PROTO_MOTOR_BENCH_FLAG_OVERRUN_STOP   0x04u

#define PROTO_MOTOR_BUSFLAG_BUS_OFF       0x01u
#define PROTO_MOTOR_BUSFLAG_ERROR_PASSIVE 0x02u
#define PROTO_MOTOR_BUSFLAG_ERROR_WARNING 0x04u

/* 字段顺序**按对齐分组**（u32 -> i16 -> u16 -> u8）而不是按线上顺序：
 * 线格式由 ProtoMotor_EncodeSnapshot 的显式偏移决定，结构体只当容器，分成组才不会引入填充字节
 * （否则 sizeof 会变成 52，下面的编译期断言会直接报错）。 */
typedef struct
{
    uint32_t frames;
    uint32_t can1_rx_frames;
    uint32_t can1_rx_route_hits;
    uint32_t can1_rx_ignored;
    uint32_t can1_hal_errors;
    uint32_t can1_rx_fifo_overrun;
    uint32_t bench_frames;
    uint32_t can1_tx_sent;
    uint32_t can1_last_ignored;
    uint32_t reserved4;
    int32_t  position_counts;
    int32_t  position_setpoint;
    uint32_t position_glitches;
    int16_t  speed_rpm;
    int16_t  current_raw;
    int16_t  bench_current_raw;
    uint16_t std_id;
    uint16_t angle_counts;
    uint16_t age_ms;
    int16_t  inner_speed_setpoint;
    uint8_t  motor_id;
    uint8_t  flags;
    uint8_t  temperature_c;
    uint8_t  can1_start_failures;
    uint8_t  bench_active;
    uint8_t  bench_flags;
    uint8_t  can1_tec;
    uint8_t  can1_rec;
    uint8_t  can1_lec;
    uint8_t  can1_status_flags;
    uint8_t  loop_mode;
    uint8_t  loop_saturated;
} ProtoMotorBenchSnapshot_t;

uint16_t ProtoMotor_EncodeRequest(uint8_t *payload, uint16_t capacity,
                                  uint8_t op, uint8_t motor_id, int16_t current_raw);
uint16_t ProtoMotor_EncodeSnapshot(uint8_t *payload, uint16_t capacity,
                                   const ProtoMotorBenchSnapshot_t *message);

/* 解析请求：长度/op/motor_id 任一非法返回 0（调用方回 ERR_LENGTH）。 */
int ProtoMotor_DecodeRequest(const uint8_t *payload, uint16_t length,
                             uint8_t *op, uint8_t *motor_id, int16_t *current_raw);

#endif /* SHARED_PROTOCOL_MOTOR_MESSAGES_H */
