#include "mpu6600.h"

#include "main.h"      /* IMU_CS_Pin / IMU_CS_GPIO_Port / IMU_INT_Pin 由 CubeMX 生成 */
#include "spi.h"       /* hspi5 */
#include "stm32f4xx_hal.h"

/* 寄存器地址（用途见头文件注释） */
#define MPU6600_REG_SMPLRT_DIV   0x19u
#define MPU6600_REG_CONFIG       0x1Au
#define MPU6600_REG_GYRO_CONFIG  0x1Bu
#define MPU6600_REG_ACCEL_CONFIG 0x1Cu
#define MPU6600_REG_INT_PIN_CFG  0x37u
#define MPU6600_REG_INT_ENABLE   0x38u
#define MPU6600_REG_ACCEL_XOUT_H 0x3Bu
#define MPU6600_REG_USER_CTRL    0x6Au
#define MPU6600_REG_PWR_MGMT_1   0x6Bu
#define MPU6600_REG_PWR_MGMT_2   0x6Cu
#define MPU6600_REG_WHO_AM_I     0x75u

#define MPU6600_BURST_LENGTH     14u     /* accel 6 + temp 2 + gyro 6 */

#define MPU6600_DEVICE_RESET     0x80u   /* PWR_MGMT_1: DEVICE_RESET */
#define MPU6600_CLKSEL_PLL_XGYRO 0x01u   /* PWR_MGMT_1: 时钟取陀螺 X 参考的 PLL */
#define MPU6600_AXES_ALL_ON      0x00u   /* PWR_MGMT_2: 九轴全开 */
#define MPU6600_SPI_ONLY         0x10u   /* USER_CTRL: I2C_IF_DIS */
#define MPU6600_DLPF_42HZ        0x03u   /* CONFIG: DLPF_CFG=3 */
#define MPU6600_GYRO_FS_2000DPS  0x18u   /* GYRO_CONFIG: FS_SEL=3，无自检 */
#define MPU6600_ACCEL_FS_8G      0x10u   /* ACCEL_CONFIG: AFS_SEL=2，无自检 */
#define MPU6600_INT_LATCH_CLEAR  0x30u   /* INT_PIN_CFG: LATCH_INT_EN | INT_ANYRD_2CLEAR */
#define MPU6600_INT_DATA_RDY     0x01u   /* INT_ENABLE: RAW_DATA_RDY_EN */

#define MPU6600_SPI_TIMEOUT_MS   20u
/* 软复位后的等待：手册 100ms，这块芯片实测 100ms 会把随后写的配置全部吞掉，取 200ms。 */
#define MPU6600_RESET_DELAY_MS   200u
#define MPU6600_PLL_DELAY_MS     10u
#define MPU6600_VERIFY_ATTEMPTS  3u
#define MPU6600_PROBE_WAIT_MS    5u

static volatile Mpu6600Diag_t s_diag;

static int16_t Mpu6600_ToInt16(uint8_t high, uint8_t low)
{
    return (int16_t)(((uint16_t)high << 8) | (uint16_t)low);
}

static void Mpu6600_CsIdle(void)
{
    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
}

static void Mpu6600_CsSelect(void)
{
    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);
}

/* 上电后芯片默认在 I2C 模式：走一遍片选（拉低再放开）把它锁到 SPI。 */
static void Mpu6600_SpiModeLatch(void)
{
    Mpu6600_CsIdle();
    Mpu6600_CsSelect();
    HAL_Delay(1u);
    Mpu6600_CsIdle();
}

static int Mpu6600_WriteReg(uint8_t reg, uint8_t value)
{
    uint8_t tx[2];

    tx[0] = (uint8_t)(reg & 0x7Fu);   /* bit7=0 -> 写 */
    tx[1] = value;
    Mpu6600_CsIdle();
    Mpu6600_CsSelect();
    if (HAL_SPI_Transmit(&hspi5, tx, 2u, MPU6600_SPI_TIMEOUT_MS) != HAL_OK)
    {
        Mpu6600_CsIdle();
        s_diag.spi_errors += 1u;
        return 0;
    }
    Mpu6600_CsIdle();
    return 1;
}

/* 家族 SPI 读：地址字节 bit7=1，其后第一个字节就是数据，没有 dummy 字节。 */
static int Mpu6600_ReadRegs(uint8_t reg, uint8_t *buf, uint16_t length)
{
    uint8_t  tx[MPU6600_BURST_LENGTH + 2u];
    uint8_t  rx[MPU6600_BURST_LENGTH + 2u];
    uint16_t total = (uint16_t)(length + 1u);
    uint16_t index;

    if ((buf == 0) || (length == 0u) || (total > (uint16_t)sizeof(tx)))
    {
        return 0;
    }
    for (index = 0u; index < total; ++index)
    {
        tx[index] = 0xFFu;
        rx[index] = 0u;
    }
    tx[0] = (uint8_t)(reg | 0x80u);

    Mpu6600_CsIdle();
    Mpu6600_CsSelect();
    if (HAL_SPI_TransmitReceive(&hspi5, tx, rx, total, MPU6600_SPI_TIMEOUT_MS) != HAL_OK)
    {
        Mpu6600_CsIdle();
        s_diag.spi_errors += 1u;
        return 0;
    }
    Mpu6600_CsIdle();

    for (index = 0u; index < length; ++index)
    {
        buf[index] = rx[index + 1u];
    }
    return 1;
}

static uint8_t Mpu6600_ReadReg1(uint8_t reg)
{
    uint8_t v = 0xFFu;

    (void)Mpu6600_ReadRegs(reg, &v, 1u);
    return v;
}

/* 写配置并立刻回读校验：不一致就重写（最多 3 次）。为什么不能只写不验：
 * 实测这块芯片复位尾部会吞掉随后的写，而 SPI 本身返回成功——不校验就完全看不出来。 */
static int Mpu6600_WriteRegVerified(uint8_t reg, uint8_t value)
{
    uint8_t attempt;

    for (attempt = 0u; attempt < MPU6600_VERIFY_ATTEMPTS; ++attempt)
    {
        if (Mpu6600_WriteReg(reg, value) != 0)
        {
            if (Mpu6600_ReadReg1(reg) == value)
            {
                return 1;
            }
        }
    }
    s_diag.verify_failures += 1u;
    return 0;
}

/* 配置回读 + 一帧原始数据 + INT 引脚电平：把"没数据"拆成可分别修的情况。 */
static void Mpu6600_SelfCheck(void)
{
    int16_t accel[3] = { 0, 0, 0 };
    int16_t gyro[3]  = { 0, 0, 0 };
    float   temp_c   = 0.0f;
    int     index;

    s_diag.rb_who_am_i     = Mpu6600_ReadReg1(MPU6600_REG_WHO_AM_I);
    s_diag.rb_pwr_mgmt_1   = Mpu6600_ReadReg1(MPU6600_REG_PWR_MGMT_1);
    s_diag.rb_pwr_mgmt_2   = Mpu6600_ReadReg1(MPU6600_REG_PWR_MGMT_2);
    s_diag.rb_user_ctrl    = Mpu6600_ReadReg1(MPU6600_REG_USER_CTRL);
    s_diag.rb_smplrt_div   = Mpu6600_ReadReg1(MPU6600_REG_SMPLRT_DIV);
    s_diag.rb_config       = Mpu6600_ReadReg1(MPU6600_REG_CONFIG);
    s_diag.rb_gyro_config  = Mpu6600_ReadReg1(MPU6600_REG_GYRO_CONFIG);
    s_diag.rb_accel_config = Mpu6600_ReadReg1(MPU6600_REG_ACCEL_CONFIG);
    s_diag.rb_int_pin_cfg  = Mpu6600_ReadReg1(MPU6600_REG_INT_PIN_CFG);
    s_diag.rb_int_enable   = Mpu6600_ReadReg1(MPU6600_REG_INT_ENABLE);

    if (Mpu6600_ReadAll(gyro, accel, &temp_c) != 0)
    {
        s_diag.probe_ok = 1u;
        for (index = 0; index < 3; ++index)
        {
            s_diag.probe_accel[index] = accel[index];
            s_diag.probe_gyro[index]  = gyro[index];
        }
        s_diag.probe_temp_c = temp_c;
    }
    else
    {
        s_diag.probe_ok = 0u;
    }

    /* 上面这次读已清掉锁存的数据就绪，此刻应是空闲电平；再等 5ms（1kHz 采样够好几次）
     * 看数据就绪会不会自己把它拉起来。 */
    s_diag.int_pin_level = (uint8_t)((HAL_GPIO_ReadPin(IMU_INT_GPIO_Port, IMU_INT_Pin) != GPIO_PIN_RESET) ? 1u : 0u);
    HAL_Delay(MPU6600_PROBE_WAIT_MS);
    s_diag.int_pin_latched = (uint8_t)((HAL_GPIO_ReadPin(IMU_INT_GPIO_Port, IMU_INT_Pin) != GPIO_PIN_RESET) ? 1u : 0u);
}

int Mpu6600_Init(void)
{
    uint8_t chip_id = 0u;
    int     ok = 1;

    s_diag.init_count += 1u;

    Mpu6600_CsIdle();
    Mpu6600_SpiModeLatch();

    if (Mpu6600_WriteReg(MPU6600_REG_PWR_MGMT_1, MPU6600_DEVICE_RESET) == 0) { ok = 0; }
    HAL_Delay(MPU6600_RESET_DELAY_MS);   /* 见头文件实测记录 3)：这块芯片 100ms 不够 */

    if (Mpu6600_WriteRegVerified(MPU6600_REG_PWR_MGMT_1, MPU6600_CLKSEL_PLL_XGYRO) == 0) { ok = 0; }
    HAL_Delay(MPU6600_PLL_DELAY_MS);
    if (Mpu6600_WriteRegVerified(MPU6600_REG_PWR_MGMT_2, MPU6600_AXES_ALL_ON) == 0) { ok = 0; }
    if (Mpu6600_WriteRegVerified(MPU6600_REG_USER_CTRL, MPU6600_SPI_ONLY) == 0) { ok = 0; }
    if (Mpu6600_WriteRegVerified(MPU6600_REG_SMPLRT_DIV, 0x00u) == 0) { ok = 0; }
    if (Mpu6600_WriteRegVerified(MPU6600_REG_CONFIG, MPU6600_DLPF_42HZ) == 0) { ok = 0; }
    if (Mpu6600_WriteRegVerified(MPU6600_REG_GYRO_CONFIG, MPU6600_GYRO_FS_2000DPS) == 0) { ok = 0; }
    if (Mpu6600_WriteRegVerified(MPU6600_REG_ACCEL_CONFIG, MPU6600_ACCEL_FS_8G) == 0) { ok = 0; }
    if (Mpu6600_WriteRegVerified(MPU6600_REG_INT_PIN_CFG, MPU6600_INT_LATCH_CLEAR) == 0) { ok = 0; }
    if (Mpu6600_WriteRegVerified(MPU6600_REG_INT_ENABLE, MPU6600_INT_DATA_RDY) == 0) { ok = 0; }
    HAL_Delay(5u);

    if (Mpu6600_ReadRegs(MPU6600_REG_WHO_AM_I, &chip_id, 1u) == 0) { ok = 0; }
    s_diag.last_chip_id = chip_id;

    Mpu6600_SelfCheck();   /* 无论成败都留证据 */

    if ((ok == 0) || (chip_id != MPU6600_WHO_AM_I_VALUE))
    {
        s_diag.init_failures += 1u;
        return 0;
    }
    return 1;
}

int Mpu6600_ReadAll(int16_t gyro_raw[3], int16_t accel_raw[3], float *temperature_c)
{
    uint8_t buf[MPU6600_BURST_LENGTH];

    if ((gyro_raw == 0) && (accel_raw == 0) && (temperature_c == 0))
    {
        return 0;
    }
    if (Mpu6600_ReadRegs(MPU6600_REG_ACCEL_XOUT_H, buf, MPU6600_BURST_LENGTH) == 0)
    {
        s_diag.read_failures += 1u;
        return 0;
    }

    /* 顺序按寄存器块排列：accel(6) -> temp(2) -> gyro(6)，全部小端。 */
    if (accel_raw != 0)
    {
        accel_raw[0] = Mpu6600_ToInt16(buf[0], buf[1]);
        accel_raw[1] = Mpu6600_ToInt16(buf[2], buf[3]);
        accel_raw[2] = Mpu6600_ToInt16(buf[4], buf[5]);
    }
    if (temperature_c != 0)
    {
        *temperature_c = ((float)Mpu6600_ToInt16(buf[6], buf[7]) * MPU6600_TEMP_LSB_TO_C) +
                         MPU6600_TEMP_OFFSET_C;
    }
    if (gyro_raw != 0)
    {
        gyro_raw[0] = Mpu6600_ToInt16(buf[8], buf[9]);
        gyro_raw[1] = Mpu6600_ToInt16(buf[10], buf[11]);
        gyro_raw[2] = Mpu6600_ToInt16(buf[12], buf[13]);
    }
    return 1;
}

int Mpu6600_ReadGyroRaw(int16_t raw[3])
{
    if (raw == 0)
    {
        return 0;
    }
    return Mpu6600_ReadAll(raw, 0, 0);
}

int Mpu6600_ReadAccelRaw(int16_t raw[3])
{
    if (raw == 0)
    {
        return 0;
    }
    return Mpu6600_ReadAll(0, raw, 0);
}

int Mpu6600_ReadTemperature(float *temperature_c)
{
    if (temperature_c == 0)
    {
        return 0;
    }
    if (Mpu6600_ReadAll(0, 0, temperature_c) == 0)
    {
        s_diag.temp_failures += 1u;
        return 0;
    }
    return 1;
}

void Mpu6600_GyroRawToChipRadS(const int16_t raw[3], float sensor_rad_s[3])
{
    if ((raw == 0) || (sensor_rad_s == 0))
    {
        return;
    }
    sensor_rad_s[0] = (float)raw[0] * MPU6600_GYRO_LSB_TO_RAD_S;
    sensor_rad_s[1] = (float)raw[1] * MPU6600_GYRO_LSB_TO_RAD_S;
    sensor_rad_s[2] = (float)raw[2] * MPU6600_GYRO_LSB_TO_RAD_S;
}

void Mpu6600_AccelRawToChipMps2(const int16_t raw[3], float sensor_mps2[3])
{
    if ((raw == 0) || (sensor_mps2 == 0))
    {
        return;
    }
    sensor_mps2[0] = (float)raw[0] * MPU6600_ACCEL_LSB_TO_MPS2;
    sensor_mps2[1] = (float)raw[1] * MPU6600_ACCEL_LSB_TO_MPS2;
    sensor_mps2[2] = (float)raw[2] * MPU6600_ACCEL_LSB_TO_MPS2;
}

void Mpu6600_GetDiagnostics(Mpu6600Diag_t *out)
{
    if (out != 0)
    {
        *out = s_diag;
    }
}
