#ifndef SHARED_PROTOCOL_IMU_MESSAGES_H
#define SHARED_PROTOCOL_IMU_MESSAGES_H

#include <stdint.h>

/* IMU 原始数据读回消息：
 *   IMU_QUERY(0x44) 主机 -> APP：op=0 读一帧当前样本与计数，op=1 请求重新标定陀螺零偏。
 *   响应 payload 形状固定（见下），三十二位浮点按 IEEE-754 binary32 小端传输。
 *
 * 为什么允许浮点：角速度的 SI 单位是 rad/s，消费方就是算法与上位机显示；
 * 改成定点要先替所有人决定标度，反而多一层可能出错的换算。线格式只有浮点标量，
 * 不发送 C 结构体（ADR-013），并且由固定向量钉住字节序与编码。
 *
 * P7.2 起同一响应里带回加计与温度：0..55 的陀螺部分**逐字节不变**（P7.1 的向量与测试
 * 继续有效），加计与温度追加在 56 之后。没有新开 msg_id 是因为它们是同一份 IMU 快照
 * 的字段，而 --imu 一次读回比让上位机发两条命令再拼接更不容易出现时间错配。
 *
 * 槽位顺序即协议；字节偏移不能改。 */
#define PROTO_IMU_OP_READ      0u
#define PROTO_IMU_OP_CALIBRATE 1u   /* 请求重新标定陀螺零偏（设备须静止） */
#define PROTO_IMU_OP_MONITOR   2u   /* 只读：IMU 任务栈水位与单次采样耗时（P7.2 补测项） */

#define PROTO_IMU_QUERY_BYTES 4u   /* u8 op + 保留 3B */

/* ---- 陀螺（P7.1，偏移不变） ----
 * +0  f32 gyro_rad_s[3]          已减零偏（未标定时为原始换算值）
 * +12 f32 gyro_bias_rad_s[3]     当前零偏估计
 * +24 u32 sample_timestamp_us    陀螺 DRDY 时刻
 * +28 u32 sample_interval_us     与上一已发布样本的真实间隔（首个样本为 0）
 * +32 u32 drdy_isr_count         EXTI9_5 中断次数
 * +36 u32 sample_count           成功发布的陀螺样本数
 * +40 u32 read_failures          陀螺 SPI 读失败次数
 * +44 u32 missed_count           未取走就再次到来的陀螺 DRDY 次数
 * +48 u32 notifications          任务取到的通知个数（陀螺与加计共用，用于交叉校核）
 * +52 u8 calibrated +53 u8 chip_ok +54 u8 gyro_last_chip_id +55 u8 calibration_state
 *
 * ---- 加速度计与温度（P7.2 追加） ----
 * +56  f32 acc_mps2[3]           比力，未去重力、未滤波（姿态层负责）
 * +68  u32 acc_timestamp_us      加计采样时刻（A 板 MPU6600 单 INT：EXTI9_5/PB8，与陀螺同一时刻）
 * +72  u32 acc_interval_us       与上一加计样本的间隔（首个为 0）
 * +76  u32 acc_drdy_isr_count    数据就绪中断次数（A 板与陀螺共用同一个 INT）
 * +80  u32 acc_sample_count      成功发布的加计样本数
 * +84  u32 acc_missed_count      未取走就再次到来的加计 DRDY 次数
 * +88  u32 acc_read_failures     加计 SPI 读失败次数
 * +92  f32 temperature_c         °C（温度传感器在加速度计 die 上）
 * +96  u32 temperature_samples   已成功读到的温度次数（加计 1600Hz / 64 = 25Hz）
 * +100 u32 temperature_read_failures
 * +104 u8 accel_chip_ok +105 u8 accel_last_chip_id +106 u8 acc_valid +107 u8 temperature_valid
 *
 * 108 字节正好不超 UART_TX_SERVICE_MAX_FRAME_BYTES(128) - 16 - 2 = 110 的载荷上限。 */
#define PROTO_IMU_SNAPSHOT_BYTES 108u

/* op=2 的响应与上面的快照**故意分开**：栈水位与执行时间是"资源证据"，
 * 不是 IMU 样本，混进 108 字节快照既会挤爆 UART 帧预算（上限 110），
 * 也会让"样本"这个语义变脏。
 * +0  u16 imu_task_stack_free_words   IMU 任务栈剩余（word，读取时向 FreeRTOS 取）
 * +2  u16 gyro_exec_us_max            单次陀螺采样含读+换算+发布的最大执行时间（us）
 * +4  u16 accel_exec_us_max           单次加计采样同上
 * +6  u16 reserved=0
 * +8  u32 exec_sample_count           参与计时的采样次数（陀螺+加计）
 * +12 u16 gyro_exec_us_p50  +14 u16 gyro_exec_us_p95
 * +16 u16 accel_exec_us_p50 +18 u16 accel_exec_us_p95
 * +20 u32 reserved2=0
 * max 与 p95 都给：max 会被更高优先级任务的抢占污染，p95 才是尾部典型值。
 * 时基是 1us 的 Timebase，所以耗时量化到 1us，且**把取时刻本身的开销算进去**（偏保守）。 */
#define PROTO_IMU_MONITOR_BYTES 24u

typedef struct
{
    uint16_t imu_task_stack_free_words;
    uint16_t gyro_exec_us_max;
    uint16_t accel_exec_us_max;
    uint16_t reserved;
    uint32_t exec_sample_count;
    uint16_t gyro_exec_us_p50;
    uint16_t gyro_exec_us_p95;
    uint16_t accel_exec_us_p50;
    uint16_t accel_exec_us_p95;
    uint32_t reserved2;
} ProtoImuMonitor_t;

typedef struct
{
    /* 陀螺（P7.1） */
    float    gyro_rad_s[3];
    float    gyro_bias_rad_s[3];
    uint32_t sample_timestamp_us;
    uint32_t sample_interval_us;
    uint32_t drdy_isr_count;
    uint32_t sample_count;
    uint32_t read_failures;
    uint32_t missed_count;
    uint32_t notifications;
    uint8_t  calibrated;
    uint8_t  chip_ok;
    uint8_t  last_chip_id;
    uint8_t  calibration_state;

    /* 加速度计与温度（P7.2） */
    float    acc_mps2[3];
    uint32_t acc_timestamp_us;
    uint32_t acc_interval_us;
    uint32_t acc_drdy_isr_count;
    uint32_t acc_sample_count;
    uint32_t acc_missed_count;
    uint32_t acc_read_failures;
    float    temperature_c;
    uint32_t temperature_samples;
    uint32_t temperature_read_failures;
    uint8_t  accel_chip_ok;
    uint8_t  accel_last_chip_id;
    uint8_t  acc_valid;
    uint8_t  temperature_valid;
} ProtoImuSnapshot_t;

uint16_t ProtoImu_EncodeRequest(uint8_t *payload, uint16_t capacity, uint8_t op);
uint16_t ProtoImu_EncodeSnapshot(uint8_t *payload, uint16_t capacity,
                                  const ProtoImuSnapshot_t *message);

uint16_t ProtoImu_EncodeMonitor(uint8_t *payload, uint16_t capacity,
                                 const ProtoImuMonitor_t *message);

/* 解析请求；长度或 op 取值非法时返回 0，调用方据此回 ERR_LENGTH。 */
int ProtoImu_DecodeRequest(const uint8_t *payload, uint16_t length, uint8_t *op);

#endif /* SHARED_PROTOCOL_IMU_MESSAGES_H */
