#ifndef APP_USER_SERVICE_IMU_SERVICE_H
#define APP_USER_SERVICE_IMU_SERVICE_H

#include <stdint.h>

#include "bb_imu.h"

/* IMU 采样服务：一个静态任务拥有 MPU6600 的 SPI 读取。A 板只有**一个**数据就绪脚
 * （PB8 -> EXTI9_5），但陀螺/加计/温度在芯片内是同一个寄存器块，所以一个中断同时点亮
 * 陀螺与加计两条采样路径，两条路径用的是同一个时刻。器件驱动输出芯片坐标 SI 数据，
 * 本服务通过 imu_calibration 转成机体系后发布 ImuSampleBB。上电直接使用源码校准，
 * 不再假设板子上电后一秒必然静止。
 *
 * 发布契约：**一次数据就绪只发布一次**（陀螺与加计在同一次 publish 里一起更新）。
 * 分成两次发布会让消费者读到"陀螺已更新、加计还没更新"的那一拍——上板表现为
 * 陀螺/加计时间戳相差正好一个采样周期（A9 偶发失败），所以两条采样路径只填结构体，
 * 由 ImuService_Run 统一发布。 */

typedef struct
{
    uint32_t drdy_isr_count;
    uint32_t notifications;
    uint32_t sample_count;
    uint32_t read_failures;
    uint32_t missed_count;
    uint32_t recalibrations;       /* 成功写入 RAM 零偏的次数 */
    uint32_t calibration_rejections;
    uint32_t bias_samples;

    uint32_t acc_drdy_isr_count;
    uint32_t acc_sample_count;
    uint32_t acc_missed_count;
    uint32_t acc_read_failures;
    uint32_t temperature_samples;
    uint32_t temperature_read_failures;

    uint32_t gyro_exec_us_max;
    uint32_t accel_exec_us_max;
    uint32_t exec_sample_count;
    uint16_t gyro_exec_us_p50;
    uint16_t gyro_exec_us_p95;
    uint16_t accel_exec_us_p50;
    uint16_t accel_exec_us_p95;

    uint8_t  chip_ok;
    uint8_t  accel_chip_ok;
    uint8_t  calibrated;           /* 源码或 RAM 零偏是否合法 */
    uint8_t  calibration_state;    /* ImuCalibrationState_e */
    uint8_t  source_config_invalid;
    uint8_t  reserved[3];
} ImuServiceDiag_t;

int ImuService_CreateTask(void);
void ImuService_DataReadyFromISR(uint32_t timestamp_us);

/* 请求一次 RAM 静止校准。必须连续满足静止判据约 1 秒；检测到运动就拒绝，旧零偏继续有效。
 * 结果从 ImuSampleBB.calibration_state 读取。 */
void ImuService_RequestCalibration(void);

void ImuService_GetDiagnostics(ImuServiceDiag_t *out);
uint32_t ImuService_GetStackFreeWords(void);

#endif /* APP_USER_SERVICE_IMU_SERVICE_H */
