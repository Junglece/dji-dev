/* BMI088内部寄存器配置、采集与换算；业务只读取bmi088.h。 */
#ifndef TRANSPORT_BMI088_H
#define TRANSPORT_BMI088_H

#include "bmi088.h"

typedef struct
{
    uint32_t gyro_read_failures;
    uint32_t accel_read_failures;
    uint32_t temperature_read_failures;
    uint8_t gyro_chip_ok;
    uint8_t accel_chip_ok;
    uint8_t gyro_chip_id;
    uint8_t accel_chip_id;
} Bmi088TransportDiagnostics_t;

/* 复制器件诊断，不访问SPI；由设备任务或其诊断临界区调用。 */
void Bmi088Transport_GetDiagnostics(Bmi088TransportDiagnostics_t *diagnostics);

/* 仅设备任务调用：初始化两芯片，不创建任务。 */
int Bmi088Transport_Init(const Bmi088Connection_t *connection);
/* 读取芯片轴角速度rad/s；失败不改输出。 */
int Bmi088Transport_ReadGyro(float gyro_rad_s[3]);
/* 读取芯片轴比力m/s²；失败不改输出。 */
int Bmi088Transport_ReadAccel(float accel_mps2[3]);
/* 读取温度°C；失败不改输出。 */
int Bmi088Transport_ReadTemperature(float *temperature_c);

#endif
