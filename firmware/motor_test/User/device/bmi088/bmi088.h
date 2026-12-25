/* BMI088完整结果与启动入口；原始量为芯片轴SI。 */
#ifndef BMI088_H
#define BMI088_H

#include <stdint.h>
#include "board/board_spi.h"

/* APP绑定逻辑端点；实际SPI和片选映射仅存在于Board。 */
typedef struct
{
    BoardSpiDevice_e gyro;
    BoardSpiDevice_e accel;
} Bmi088Connection_t;

/* 一份完整设备结果；原始量是芯片轴 SI，姿态是机体到世界的旋转。 */
typedef struct
{
    uint32_t timestamp_us; /* 本轮陀螺仪 DRDY 时刻，单位 us。 */
    float gyro_sensor_rad_s[3];
    float accel_sensor_mps2[3];
    float temperature_c;
    float quaternion_wxyz[4];
    float euler_rad[3];     /* roll / pitch / yaw；无绝对航向。 */
    float gyro_body_rad_s[3]; /* 融合使用的参考系角速度；已扣零偏并换轴，原始量仍单独保留。 */
    uint8_t attitude_flags; /* bit0=有效，bit1=加计降权，bit2=首次重力对齐。 */
    uint8_t reserved[3];
} ImuOutput_t;

typedef struct
{
    uint32_t drdy_count;
    uint32_t notifications;
    uint32_t coalesced_count;
    uint32_t output_count;
    uint32_t last_dt_us;
    uint32_t dt_rejected_count;
    uint32_t exec_us_max;
    uint32_t stack_free_words;
    uint32_t gyro_read_failures;
    uint32_t accel_read_failures;
    uint32_t temperature_read_failures;
    uint8_t gyro_chip_ok;
    uint8_t accel_chip_ok;
    uint8_t gyro_chip_id;
    uint8_t accel_chip_id;
} Bmi088Diagnostics_t;

/* 消费者读取：不访问SPI，不触发解算。 */
/* 任务消费者复制最新完整结果，不取走队列项；首次发布前返回 0。 */
int Bmi088_GetOutput(ImuOutput_t *output);
/* 任务上下文读取诊断；计数是观测值，不作为样本字段的时间基准。 */
void Bmi088_GetDiagnostics(Bmi088Diagnostics_t *diagnostics);

/* 启动与中断接入：由APP创建任务，由EXTI通知；普通业务不调用。 */
/* 调度器前创建长度1空结果队列，不初始化芯片或创建任务。 */
int Bmi088_InitOutput(void);
/* APP集中创建的任务；argument指向任务生命周期内有效的const Bmi088Connection_t。 */
void Bmi088_Task(void *argument);
/* gyro DRDY ISR记录最新时刻并通知设备任务，不读取SPI。 */
void Bmi088_GyroDrdyFromISR(uint32_t timestamp_us);

#endif
