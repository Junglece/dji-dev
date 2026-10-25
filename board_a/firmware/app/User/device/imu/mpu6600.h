#ifndef APP_USER_DEVICE_IMU_MPU6600_H
#define APP_USER_DEVICE_IMU_MPU6600_H

#include <stdint.h>

/* A 板板载六轴 MPU6600 的器件层（SPI5 + 片选 PF6 + 数据就绪 INT -> PB8）。
 *
 * 为什么只有一个器件文件：BMI088 是两颗独立裸片（陀螺 + 加计）各有片选与数据就绪，
 * 所以 C 板是两个文件；MPU6600 是**一颗芯片**，陀螺/加计/温度在同一寄存器块里连续
 * 排列（0x3B..0x48：accel 6B + temp 2B + gyro 6B，小端），所以一个器件文件、
 * 一个片选、一个数据就绪中断，Mpu6600_ReadAll() 一次 14 字节突发把三样一起读回。
 *
 * 边界：只管"陀螺转多快、加计受多大力、芯片多热"和"芯片是否可用"，不决定采样时机、
 * 不做零偏补偿、不发布主题。输出是芯片坐标系 SI；安装方向与校准属于 imu_calibration。
 *
 * ============================ 上板实测记录（2026-09-24）============================
 * 1) WHO_AM_I 实测 = **0x70**，不是 MPU-6000/6050 的 0x68。原理图丝印写 "MPU6600"，
 *    实际是 MPU-6500/9250 家族。首版按 0x68 猜 -> 初始化失败；诊断里的 last_chip_id
 *    给出 0x70，改成 0x70 后通过。教训：期望值必须由实测固定，不要凭型号猜。
 * 2) SPI mode 0（CPOL=0/CPHA=0）、APB2 90 MHz / 32 = **2.8125 MHz 实测可用**。
 * 3) **软复位后 100ms 不够**：实测复位尾部会把随后写的配置寄存器全部吞掉——回读
 *    WHO_AM_I 正常（0x70）而 user_ctrl/config/gyro_config/accel_config/int_pin_cfg/
 *    int_enable 全部是复位默认 0x00，于是 INT_ENABLE=0、PB8 永远没有数据就绪中断。
 *    用"写->立刻回读->20ms 后再回读"的探针定位：探针的写能留住，说明不是写通路坏，
 *    而是复位尾部吞写。修法两条一起上：复位延时 100ms -> **200ms**，并且**每个配置
 *    寄存器写完立刻回读校验**（不一致就重写，最多 3 次），失败计 verify_failures。
 * ================================================================================ */

#define MPU6600_WHO_AM_I_VALUE      0x70u   /* 上板实测 2026-09-24 */

#define MPU6600_GYRO_RANGE_DPS      2000.0f
#define MPU6600_ACCEL_RANGE_G       8.0f
#define MPU6600_GYRO_LSB_TO_RAD_S   (MPU6600_GYRO_RANGE_DPS * 0.017453292519943295f / 32768.0f)
#define MPU6600_ACCEL_LSB_TO_MPS2   (MPU6600_ACCEL_RANGE_G * 9.80665f / 32768.0f)
#define MPU6600_TEMP_LSB_TO_C       (1.0f / 340.0f)
#define MPU6600_TEMP_OFFSET_C       36.53f

typedef struct
{
    uint32_t spi_errors;       /* SPI 读写失败次数（超时/忙） */
    uint32_t init_failures;    /* 初始化失败次数 */
    uint32_t read_failures;    /* 采样读失败次数 */
    uint32_t temp_failures;    /* 温度读失败次数 */
    uint32_t init_count;       /* 初始化被调用次数 */
    uint32_t verify_failures;  /* 配置寄存器写-读校验连续失败次数（3 次仍不一致才计） */

    uint8_t  last_chip_id;     /* 最近一次读到的 WHO_AM_I，区分"没接"和"接错" */

    /* 配置回读自检（初始化末尾逐个回读）。期望值见 mpu6600.c 顶部注释。 */
    uint8_t  rb_who_am_i;
    uint8_t  rb_pwr_mgmt_1;
    uint8_t  rb_pwr_mgmt_2;
    uint8_t  rb_user_ctrl;
    uint8_t  rb_smplrt_div;
    uint8_t  rb_config;
    uint8_t  rb_gyro_config;
    uint8_t  rb_accel_config;
    uint8_t  rb_int_pin_cfg;
    uint8_t  rb_int_enable;

    /* 不依赖中断的一帧原始数据；能读到非零且在变的数说明传感器在转换。 */
    uint8_t  probe_ok;
    uint8_t  int_pin_level;    /* 刚读完（已清锁存）时 IMU_INT(PB8) 的电平：空闲应为 0 */
    uint8_t  int_pin_latched;  /* 再等 5ms 后的电平：数据就绪应把它拉起来 -> 1 */
    uint8_t  reserved[2];      /* 对齐到 2 字节边界 */

    int16_t  probe_accel[3];
    int16_t  probe_gyro[3];
    float    probe_temp_c;
} Mpu6600Diag_t;

/* 初始化：片选空闲、走一遍片选锁到 SPI 模式、软复位（等 200ms）、
 * 逐寄存器写并回读校验（PLL 时钟/九轴全开/关 I2C/1kHz/DLPF/量程/中断），
 * 最后做配置回读 + 一帧原始数据 + INT 电平自检。返回 1 成功、0 失败。
 * 内部约 215ms 阻塞延时，只允许在任务上下文调用。 */
int Mpu6600_Init(void);

/* 一次 14 字节突发读回陀螺/加计/温度（同一次采样）。三个出参可传 0 表示不要，但不能全 0。
 * 返回 1 成功、0 失败。 */
int Mpu6600_ReadAll(int16_t gyro_raw[3], int16_t accel_raw[3], float *temperature_c);

/* ReadAll 的单路包装，语义与 C 板器件层一一对应，方便逐条比对。 */
int Mpu6600_ReadGyroRaw(int16_t raw[3]);
int Mpu6600_ReadAccelRaw(int16_t raw[3]);

/* 读温度（°C）。返回 1 成功、0 失败；失败时不改写 *temperature_c。 */
int Mpu6600_ReadTemperature(float *temperature_c);

/* 原始计数 -> 芯片坐标系 SI；不做安装映射和零偏补偿。 */
void Mpu6600_GyroRawToChipRadS(const int16_t raw[3], float out_rad_s[3]);
void Mpu6600_AccelRawToChipMps2(const int16_t raw[3], float out_mps2[3]);

void Mpu6600_GetDiagnostics(Mpu6600Diag_t *out);

#endif /* APP_USER_DEVICE_IMU_MPU6600_H */
