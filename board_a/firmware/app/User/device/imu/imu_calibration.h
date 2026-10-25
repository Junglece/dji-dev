#ifndef APP_USER_DEVICE_IMU_IMU_CALIBRATION_H
#define APP_USER_DEVICE_IMU_IMU_CALIBRATION_H

#include "imu_config.h"

/* 纯数学校准/安装映射层：不依赖 HAL、FreeRTOS 或 Blackboard。 */
int ImuCalibration_Validate(const ImuCalibrationConfig_t *config);

void ImuCalibration_MapSensorToBody(const ImuCalibrationConfig_t *config,
                                    const float sensor[3], float body[3]);
void ImuCalibration_ApplyGyro(const ImuCalibrationConfig_t *config,
                              const float sensor_rad_s[3], float body_rad_s[3]);
void ImuCalibration_ApplyAccel(const ImuCalibrationConfig_t *config,
                               const float sensor_mps2[3], float body_mps2[3]);

#endif /* APP_USER_DEVICE_IMU_IMU_CALIBRATION_H */
