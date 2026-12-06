/* 本APP的IMU安装、固定标定和融合默认参数。 */
#ifndef CONFIG_BMI088_H
#define CONFIG_BMI088_H

#include "attitude_mahony.h"

typedef struct
{
    float gyro_bias_rad_s[3]; /* 芯片轴固定零偏(rad/s)，仅从融合输入扣除。 */
    float accel_bias_mps2[3]; /* 预留：当前不执行零偏补偿。 */
    float accel_scale[3];     /* 预留：当前不执行比例补偿。 */
    MahonyConfig_t attitude;
} Bmi088Config_t;

extern const Bmi088Config_t BMI088_CONFIG;

#endif
