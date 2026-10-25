#ifndef APP_USER_CONFIG_IMU_CONFIG_H
#define APP_USER_CONFIG_IMU_CONFIG_H

#include <stdint.h>

/* IMU 的源码真值。设备端不写校准 Flash；人工静止校准只修改 RAM，确认后的值由
 * 上位机导出，再人工审查并写回本文件。 */
typedef struct
{
    float  gyro_bias_body_rad_s[3]; /* 机体系零偏；安装映射之后再扣除 */
    float  accel_bias_sensor_mps2[3];
    float  accel_scale[3];
    int8_t sensor_to_body[3][3];    /* 有符号置换矩阵，每行/列恰有一个 +1 或 -1 */
} ImuCalibrationConfig_t;

/* A 板：MPU6600 的安装方向**待上板实测**。下面这份轴映射沿用了 C 板 BMI088 的结论
 * （芯片 X前/Y左/Z上 -> 机体系 X前/Y右/Z下），属于"未验证继承"：它能编译、能让数据
 * 流动，但不代表在 A 板上成立。上板 L2 必须逐轴核对（静止时重力落在哪个轴/什么符号）
 * 之后再回来改这里，不许因为"能跑"就当作已验证。 */
extern const ImuCalibrationConfig_t g_imu_calibration_source;

/* 手动静止校准判据。1000 个连续合格 gyro 样本约 1 秒；任一运动样本立即拒绝，
 * 旧的有效零偏继续工作，不会在校准失败时把输出变成未校准状态。 */
#define IMU_CALIBRATION_SAMPLE_COUNT              1000u
#define IMU_CALIBRATION_GYRO_LIMIT_RAD_S          0.08f
#define IMU_CALIBRATION_GRAVITY_MPS2              9.80665f
#define IMU_CALIBRATION_ACCEL_TOLERANCE_MPS2      1.00f
#define IMU_CALIBRATION_ACCEL_MAX_AGE_US          10000u

#endif /* APP_USER_CONFIG_IMU_CONFIG_H */
