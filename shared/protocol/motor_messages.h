/* 退役电机台架线格式，仅保留兼容性编解码。 */
#ifndef SHARED_PROTOCOL_MOTOR_MESSAGES_H
#define SHARED_PROTOCOL_MOTOR_MESSAGES_H

#include <stdint.h>

/* 已退役的0x50电机台架线格式，仅保留编解码兼容；当前APP不接受此命令。
 * 当前单电机控制使用DjiMotor API，调参与观测使用0x48..0x4B目录协议。 */

#define PROTO_MOTOR_OP_READ        0u
#define PROTO_MOTOR_OP_SET_CURRENT 1u
#define PROTO_MOTOR_OP_STOP        2u
#define PROTO_MOTOR_OP_SET_SPEED   4u   /* 设定速度环给定（转子 rpm），同样是一次授权；
                                         * op=3 有意留空：它是上一版"租约模式"，已并入 op=1/4 */
#define PROTO_MOTOR_OP_SET_POSITION 5u  /* 设定位置环给定（转子多圈计数，i16） */
#define PROTO_MOTOR_OP_MAX         PROTO_MOTOR_OP_SET_POSITION

/* 旧4B请求：op、motor_id、i16 value，小端。仅解释历史线格式，不授予当前APP输出许可。 */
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
 * +78 i16 inner_speed_setpoint 位置环串级的外环输出（内环速度给定，rpm；纯速度环模式下=给定）
 * +80 u32 loop_dt_us_last     上一拍实测控制周期（TIM7 节拍时间戳之差，微秒）
 * +84 u32 loop_dt_us_max      本次运行实测控制周期最大值（正常运行应≈1000us）
 * +88 u32 dt_rejected         实测 dt 超过控制器有效上限而"本拍不积分"的次数（应恒为 0）
 * +92 i16 bench_limit_raw     当前器件（按 motor_id 查绑定表）的台架硬钳位
 * +94 u16 unbound_rejects     对未绑定反馈槽的下发被拒次数（命令回 ERR_PARAM；应恒为 0）
 *
 * motor_id 一直是反馈槽号（1..8 -> 0x201..0x208），能不能下发由固件绑定表决定：
 * 槽 1 = C620/M3508(ID1)，命令走 0x200；槽 5 = GM6020/M6020(ID1)，命令走 0x1FF。
 * 未绑定的槽：读（op=0）照常，命令（op=1/4/5）回 ERR_PARAM 且不产生任何输出。 */
#define PROTO_MOTOR_SNAPSHOT_BYTES 96u

#define PROTO_MOTOR_FLAG_ONLINE       0x01u
#define PROTO_MOTOR_FLAG_CAN1_STARTED 0x02u
#define PROTO_MOTOR_FLAG_SEEN         0x04u

#define PROTO_MOTOR_BENCH_FLAG_OUTPUT_ALLOWED 0x01u
#define PROTO_MOTOR_BENCH_FLAG_NONZERO        0x02u
#define PROTO_MOTOR_BENCH_FLAG_OVERRUN_STOP   0x04u

#define PROTO_MOTOR_BUSFLAG_BUS_OFF       0x01u
#define PROTO_MOTOR_BUSFLAG_ERROR_PASSIVE 0x02u
#define PROTO_MOTOR_BUSFLAG_ERROR_WARNING 0x04u

/* 结构体按对齐分组作为值容器；线上偏移由EncodeSnapshot显式写入，不按sizeof直接发送。 */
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
    uint32_t loop_dt_us_last;   /* 追加字段：控制周期实测值与 dt 拒绝次数（ADR-013 只追加） */
    uint32_t loop_dt_us_max;
    uint32_t dt_rejected;
    int16_t  bench_limit_raw;   /* 追加字段：绑定表给出的台架钳位与未绑定拒发计数 */
    uint16_t unbound_rejects;
} ProtoMotorBenchSnapshot_t;

uint16_t ProtoMotor_EncodeRequest(uint8_t *payload, uint16_t capacity,
                                  uint8_t op, uint8_t motor_id, int16_t current_raw);
uint16_t ProtoMotor_EncodeSnapshot(uint8_t *payload, uint16_t capacity,
                                   const ProtoMotorBenchSnapshot_t *message);

/* 解析请求：长度/op/motor_id 任一非法返回 0（调用方回 ERR_LENGTH）。 */
int ProtoMotor_DecodeRequest(const uint8_t *payload, uint16_t length,
                             uint8_t *op, uint8_t *motor_id, int16_t *current_raw);

#endif /* SHARED_PROTOCOL_MOTOR_MESSAGES_H */
