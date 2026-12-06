/* 本APP的IMU安装、固定标定和融合默认参数。 */
#include "config_bmi088.h"

/* 云台安装映射：参考[X,Y,Z]=芯片[Z,Y,-X]，为右手正交系。
 * 仅融合输入换轴，公开原始角速度/比力保留芯片轴；水平参考不等于已标定车头。 */
const Bmi088Config_t BMI088_CONFIG = {
    /* 本云台的固定陀螺零偏；换板、安装或温度条件变化后须重新测量确认。 */
    .gyro_bias_rad_s = {0.0005381691f, 0.0001027854f, -0.0004219633f},
    .accel_bias_mps2 = {0.0f, 0.0f, 0.0f},
    .accel_scale = {1.0f, 1.0f, 1.0f},
    .attitude = {
        .sensor_to_body = {{0.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 0.0f}, {-1.0f, 0.0f, 0.0f}},
        .tau_acc_s = 2.0f,
        .gate_lo_mps2 = 0.4f,
        .gate_hi_mps2 = 2.0f,
        .max_dt_s = 0.1f
    }
};
