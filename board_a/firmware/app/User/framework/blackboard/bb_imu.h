#ifndef APP_USER_FRAMEWORK_BLACKBOARD_BB_IMU_H
#define APP_USER_FRAMEWORK_BLACKBOARD_BB_IMU_H

#include <stdbool.h>
#include <stdint.h>

#include "bb_snapshot_core.h"

/* IMU 原始数据主题：ImuSampleBB
 * 唯一生产者：Imu Service。消费者：姿态估计、云台控制与主机读回。
 *
 * 它只表达"最近一次 IMU 样本是什么"，不表达"怎么用"。
 * 样本时间戳是**数据就绪时间**（DRDY 时刻），与快照发布时间的区别是有意的：
 * 消费方算 dt 必须用样本时间戳，不能用发布时刻。
 *
 * P7.2 起同一份快照里同时有陀螺、加速度计与温度：三者来自同一个封装里的两颗 die，
 * 但 DRDY 是各自独立的，所以**各有各的时间戳与间隔**，不共用。
 * 发布是把整份结构体一次写下去，消费方永远看到自洽的一组。
 *
 */

#define IMU_SAMPLE_VALID_GYRO       (1u << 0) /* 陀螺样本字段有效 */
#define IMU_SAMPLE_VALID_GYRO_BIAS  (1u << 1) /* 当前零偏来自合法源码或 RAM 校准 */
#define IMU_SAMPLE_VALID_ACCEL      (1u << 2) /* 加速度计样本字段有效 */
#define IMU_SAMPLE_VALID_TEMPERATURE (1u << 3) /* 温度字段有效 */

typedef enum
{
    IMU_CALIBRATION_SOURCE = 0,    /* 使用源码默认值 */
    IMU_CALIBRATION_COLLECTING,    /* 正在采集连续静止样本 */
    IMU_CALIBRATION_RAM,           /* RAM 中的手动校准值已生效 */
    IMU_CALIBRATION_REJECTED       /* 检测到运动，旧零偏继续有效 */
} ImuCalibrationState_e;

typedef struct
{
    /* ---- 陀螺 ---- */
    uint32_t sample_timestamp_us;   /* 陀螺 DRDY 时刻（Timebase，32 位，约 71.6 分钟回绕） */
    uint32_t sample_interval_us;    /* 与上一已发布样本的真实间隔；首个样本为 0 */
    float    gyro_rad_s[3];         /* 机体系、已减当前有效零偏 */
    float    gyro_bias_rad_s[3];    /* 当前零偏估计 */

    /* ---- 加速度计（P7.2 追加） ---- */
    uint32_t acc_timestamp_us;      /* 加计采样时刻（A 板 MPU6600 单 INT：与陀螺同一时刻、同一次突发读） */
    uint32_t acc_interval_us;       /* 与上一已发布加计样本的间隔；首个为 0 */
    float    acc_mps2[3];           /* 比力，m/s^2。未去重力、未滤波：那是姿态层的事 */

    /* ---- 温度（P7.2 追加） ---- */
    float    temperature_c;         /* °C。温度传感器在加速度计 die 上 */

    uint8_t  calibrated;            /* 0/1：当前零偏配置是否合法并已生效 */
    uint8_t  acc_valid;             /* 0/1：加计字段是否已写入过 */
    uint8_t  temperature_valid;     /* 0/1：温度字段是否已写入过 */
    uint8_t  calibration_state;     /* ImuCalibrationState_e */
} ImuSampleData_t;

typedef struct
{
    BlackboardMeta_t meta;   /* 必须是首成员（16B 公共元数据） */
    ImuSampleData_t data;
} ImuSampleSnapshot_t;

void ImuSampleBB_Init(void);

/* 发布一整份快照（meta 由本函数填）。只有 Imu Service 可调用。 */
void ImuSampleBB_Publish(const ImuSampleData_t *data, uint32_t valid_mask);

/* 一致读取。失败时 snapshot 保持原样不变。 */
bool ImuSampleBB_ReadLatest(ImuSampleSnapshot_t *snapshot);

uint32_t ImuSampleBB_GetReadRetries(void);

/* 注册"有发布就通知一次"的任务（传 0 取消）。用 void* 是为了不让框架头依赖 FreeRTOS 类型。
 * 通知会合并：消费方醒来只读到**最新**快照，中间样本靠快照的 meta.sequence 差值自己数。 */
void ImuSampleBB_SetNotifyTask(void *task);

#endif /* APP_USER_FRAMEWORK_BLACKBOARD_BB_IMU_H */
