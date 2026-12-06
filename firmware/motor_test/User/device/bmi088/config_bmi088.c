/* 本APP的IMU安装、固定标定和融合默认参数。 */
#include "config_bmi088.h"

/* 种子默认参考系与芯片轴一致；具体装配方向和标定值由派生APP配置。 */
const Bmi088Config_t BMI088_CONFIG = {
    .gyro_bias_rad_s = {0.0f, 0.0f, 0.0f},
    .accel_bias_mps2 = {0.0f, 0.0f, 0.0f},
    .accel_scale = {1.0f, 1.0f, 1.0f},
    .attitude = {
        .sensor_to_body = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}},
        .tau_acc_s = 2.0f,
        .gate_lo_mps2 = 0.4f,
        .gate_hi_mps2 = 2.0f,
        .max_dt_s = 0.1f
    }
};
