/* IMU结果/诊断的固定小端线格式。 */
#ifndef SHARED_PROTOCOL_IMU_MESSAGES_H
#define SHARED_PROTOCOL_IMU_MESSAGES_H

#include <stdint.h>

/* IMU_QUERY(0x44)：op=0读完整设备结果，op=2读资源诊断。
 * 浮点IEEE-754 binary32，显式小端；固定偏移，不发送裸结构体。
 * 原始量均为芯片轴SI，不应用零偏/安装补偿。 */
#define PROTO_IMU_OP_READ      0u
#define PROTO_IMU_OP_CALIBRATE 1u   /* 保留号；当前APP返回ERR_PARAM。 */
#define PROTO_IMU_OP_MONITOR   2u
#define PROTO_IMU_QUERY_BYTES  4u   /* op:u8 + reserved[3]=0 */

/* 108B完整结果/诊断映射：
 * +0  f32 gyro_rad_s[3]           芯片轴原始角速度
 * +12 f32 gyro_bias_rad_s[3]      保留=0
 * +24 u32 sample_timestamp_us     本轮解算完成时刻
 * +28 u32 sample_interval_us      本轮与前轮成功读取的gyro DRDY间隔，首轮0
 * +32 u32 drdy_isr_count          gyro通知入口次数
 * +36 u32 sample_count            完整设备结果发布数
 * +40 u32 read_failures           gyro SPI读取失败
 * +44 u32 missed_count            合并后跳过的gyro轮次数
 * +48 u32 notifications           取走的通知次数
 * +52 u8 calibrated=0；+53 u8 chip_ok；+54 u8 gyro ID；+55 u8 calibration_state=0
 * +56 f32 acc_mps2[3]             芯片轴原始比力，未去重力
 * +68 u32 acc_timestamp_us        同+24；不是独立加计采样时刻
 * +72 u32 acc_interval_us         同+28
 * +76 u32 acc_drdy_isr_count=0
 * +80 u32 acc_sample_count        同完整发布数
 * +84 u32 acc_missed_count=0
 * +88 u32 acc_read_failures       accel SPI读取失败
 * +92 f32 temperature_c          当前温度寄存器读数(°C)，不承诺内部更新率1kHz
 * +96 u32 temperature_samples     同完整发布数
 * +100 u32 temperature_read_failures
 * +104 u8 accel_chip_ok；+105 u8 accel ID；+106 u8 acc_valid；+107 u8 temperature_valid
 * 从未完整发布时响应ERR_STATE；已有旧结果仍可读，不刷新其时间戳。
 * 计数来自诊断，不承诺与查询到的样本是同一次发布事务。 */
#define PROTO_IMU_SNAPSHOT_BYTES 108u

/* op=2，24B资源诊断：
 * +0 u16最小剩余栈(word)；+2 u16一轮采集/融合/发布总耗时最大值(us，饱和65535)
 * +4/+6 u16保留=0；+8 u32完整发布数；+12..23保留=0。
 * 总耗时包含任务抢占；不另存加计耗时/分位数历史。 */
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
    /* gyro与统一轮次诊断 */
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

    /* accel与temperature */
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

/* 编码固定长度请求。 */
uint16_t ProtoImu_EncodeRequest(uint8_t *payload, uint16_t capacity, uint8_t op);
/* 编码108B结果；空间不足返回0。 */
uint16_t ProtoImu_EncodeSnapshot(uint8_t *payload, uint16_t capacity,
                                  const ProtoImuSnapshot_t *message);

/* 编码24B资源诊断。 */
uint16_t ProtoImu_EncodeMonitor(uint8_t *payload, uint16_t capacity,
                                 const ProtoImuMonitor_t *message);

/* 解析请求；长度或 op 取值非法时返回 0，调用方据此回 ERR_LENGTH。 */
int ProtoImu_DecodeRequest(const uint8_t *payload, uint16_t length, uint8_t *op);

#endif /* SHARED_PROTOCOL_IMU_MESSAGES_H */
