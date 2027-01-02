/* BMI088两颗芯片的寄存器配置、原始SI采集及读取诊断。 */
#include "transport_bmi088.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

#define GYRO_CHIP_ID      0x00u
#define GYRO_RATE_X_LSB   0x02u
#define GYRO_RANGE        0x0Fu
#define GYRO_BANDWIDTH    0x10u
#define GYRO_LPM1         0x11u
#define GYRO_SOFTRESET    0x14u
#define GYRO_INT_CTRL     0x15u
#define GYRO_INT_IO_CONF  0x16u
#define GYRO_INT_IO_MAP   0x18u
#define GYRO_LSB_TO_RAD_S 0.0010652644f /* 2000 / 32768 * pi / 180 */

#define ACCEL_CHIP_ID      0x00u
#define ACCEL_X_LSB        0x12u
#define ACCEL_TEMP_MSB     0x22u
#define ACCEL_CONF         0x40u
#define ACCEL_RANGE        0x41u
#define ACCEL_INT_MAP_DATA 0x58u
#define ACCEL_PWR_CONF     0x7Cu
#define ACCEL_PWR_CTRL     0x7Du
#define ACCEL_SOFTRESET    0x7Eu
#define ACCEL_LSB_TO_MPS2  0.00179532f /* 6 * 9.80665 / 32768 */

/* 只保存APP提供的逻辑连接，不保存实际SPI或片选引脚。 */
static Bmi088Connection_t s_imu_connection;
typedef enum { BMI088_GYRO, BMI088_ACCEL } Bmi088Chip_e;

/* Watch 观察芯片识别和 SPI 读取失败计数。 */
Bmi088TransportDiagnostics_t g_imu_spi_diag;

/* 两颗芯片均以地址和值两个字节写寄存器；Board按逻辑端点选择片选。 */
static int WriteRegister(Bmi088Chip_e chip, uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = {reg, value};
    uint8_t rx[2];
    return BoardSpi_Transfer(chip == BMI088_GYRO ? s_imu_connection.gyro : s_imu_connection.accel,
                             tx, rx, sizeof(tx));
}

/* 陀螺数据紧随地址；加计多一个dummy字节。成功后才复制数据。 */
static int ReadRegisters(Bmi088Chip_e chip, uint8_t reg, uint8_t *data, uint16_t length)
{
    uint8_t tx[8], rx[8];
    uint16_t offset = chip == BMI088_GYRO ? 1u : 2u;
    if (!data || !length || length > sizeof(rx) - offset)
        return 0;
    memset(tx, 0xFF, sizeof(tx));
    tx[0] = reg | 0x80u;
    if (!BoardSpi_Transfer(chip == BMI088_GYRO ? s_imu_connection.gyro : s_imu_connection.accel,
                            tx, rx, length + offset))
        return 0;
    memcpy(data, &rx[offset], length);
    return 1;
}

/* 配置陀螺±2000dps、1kHz/116Hz和INT3 DRDY，并核对ID。 */
static int InitGyro(void)
{
    int ok = 1;
    if (!WriteRegister(BMI088_GYRO, GYRO_SOFTRESET, 0xB6u))
        ok = 0;
    vTaskDelay(pdMS_TO_TICKS(50u));
    if (!WriteRegister(BMI088_GYRO, GYRO_LPM1, 0x00u))
        ok = 0;
    vTaskDelay(pdMS_TO_TICKS(5u));
    if (!WriteRegister(BMI088_GYRO, GYRO_RANGE, 0x00u))
        ok = 0;
    if (!WriteRegister(BMI088_GYRO, GYRO_BANDWIDTH, 0x02u))
        ok = 0;
    vTaskDelay(pdMS_TO_TICKS(5u));
    if (!WriteRegister(BMI088_GYRO, GYRO_INT_CTRL, 0x80u))
        ok = 0;
    if (!WriteRegister(BMI088_GYRO, GYRO_INT_IO_CONF, 0x0Cu))
        ok = 0;
    if (!WriteRegister(BMI088_GYRO, GYRO_INT_IO_MAP, 0x01u))
        ok = 0;
    if (!ReadRegisters(BMI088_GYRO, GYRO_CHIP_ID, &g_imu_spi_diag.gyro_chip_id, 1u))
        ok = 0;
    g_imu_spi_diag.gyro_chip_ok = (uint8_t)(ok && g_imu_spi_diag.gyro_chip_id == 0x0Fu);
    return g_imu_spi_diag.gyro_chip_ok;
}

/* 加计复位后读ID激活SPI，配置±6g、1600Hz，不启用独立DRDY。 */
static int InitAccel(void)
{
    uint8_t ignored;
    int ok = 1;
    if (!WriteRegister(BMI088_ACCEL, ACCEL_SOFTRESET, 0xB6u))
        ok = 0;
    vTaskDelay(pdMS_TO_TICKS(50u));
    (void)ReadRegisters(BMI088_ACCEL, ACCEL_CHIP_ID, &ignored, 1u);
    vTaskDelay(pdMS_TO_TICKS(5u));
    if (!WriteRegister(BMI088_ACCEL, ACCEL_PWR_CONF, 0x00u))
        ok = 0;
    vTaskDelay(pdMS_TO_TICKS(5u));
    if (!WriteRegister(BMI088_ACCEL, ACCEL_PWR_CTRL, 0x04u))
        ok = 0;
    vTaskDelay(pdMS_TO_TICKS(50u));
    if (!WriteRegister(BMI088_ACCEL, ACCEL_CONF, 0xACu))
        ok = 0;
    vTaskDelay(pdMS_TO_TICKS(5u));
    if (!WriteRegister(BMI088_ACCEL, ACCEL_RANGE, 0x01u))
        ok = 0;
    if (!WriteRegister(BMI088_ACCEL, ACCEL_INT_MAP_DATA, 0x00u))
        ok = 0;
    if (!ReadRegisters(BMI088_ACCEL, ACCEL_CHIP_ID, &g_imu_spi_diag.accel_chip_id, 1u))
        ok = 0;
    g_imu_spi_diag.accel_chip_ok = (uint8_t)(ok && g_imu_spi_diag.accel_chip_id == 0x1Eu);
    return g_imu_spi_diag.accel_chip_ok;
}

/* 两颗芯片都执行初始化，不因第一颗失败而短路第二颗。 */
int Bmi088Transport_Init(const Bmi088Connection_t *connection)
{
    int gyro_ok, accel_ok;
    if (connection == 0)
        return 0;
    s_imu_connection = *connection;
    memset(&g_imu_spi_diag, 0, sizeof(g_imu_spi_diag));
    gyro_ok = InitGyro();
    accel_ok = InitAccel();
    return gyro_ok && accel_ok;
}

/* 小端有符号计数转芯片轴rad/s，失败保持调用者输出不变。 */
int Bmi088Transport_ReadGyro(float gyro_rad_s[3])
{
    uint8_t bytes[6], i;
    if (!gyro_rad_s)
        return 0;
    if (!ReadRegisters(BMI088_GYRO, GYRO_RATE_X_LSB, bytes, sizeof(bytes)))
    {
        ++g_imu_spi_diag.gyro_read_failures;
        return 0;
    }
    for (i = 0u; i < 3u; ++i)
    {
        int16_t raw = (int16_t)((uint16_t)bytes[2u * i] | ((uint16_t)bytes[2u * i + 1u] << 8));
        gyro_rad_s[i] = (float)raw * GYRO_LSB_TO_RAD_S;
    }
    return 1;
}

/* 小端有符号计数转芯片轴比力(m/s²)，不做安装或校准补偿。 */
int Bmi088Transport_ReadAccel(float accel_mps2[3])
{
    uint8_t bytes[6], i;
    if (!accel_mps2)
        return 0;
    if (!ReadRegisters(BMI088_ACCEL, ACCEL_X_LSB, bytes, sizeof(bytes)))
    {
        ++g_imu_spi_diag.accel_read_failures;
        return 0;
    }
    for (i = 0u; i < 3u; ++i)
    {
        int16_t raw = (int16_t)((uint16_t)bytes[2u * i] | ((uint16_t)bytes[2u * i + 1u] << 8));
        accel_mps2[i] = (float)raw * ACCEL_LSB_TO_MPS2;
    }
    return 1;
}

/* 11位补码温度转°C；无效编码或SPI失败不覆盖输出。 */
int Bmi088Transport_ReadTemperature(float *temperature_c)
{
    uint8_t bytes[2];
    int32_t raw;
    if (!temperature_c)
        return 0;
    if (!ReadRegisters(BMI088_ACCEL, ACCEL_TEMP_MSB, bytes, sizeof(bytes)))
    {
        ++g_imu_spi_diag.temperature_read_failures;
        return 0;
    }
    raw = ((int32_t)bytes[0] << 3) | ((int32_t)bytes[1] >> 5);
    if (raw > 1023)
        raw -= 2048;
    if (raw == -1024)
    {
        ++g_imu_spi_diag.temperature_read_failures;
        return 0;
    }
    *temperature_c = (float)raw * 0.125f + 23.0f;
    return 1;
}

/* 任务内复制芯片ID、初始化结果和实际使用的读取失败计数。 */
void Bmi088Transport_GetDiagnostics(Bmi088TransportDiagnostics_t *diagnostics)
{
    if (diagnostics)
        *diagnostics = g_imu_spi_diag;
}
