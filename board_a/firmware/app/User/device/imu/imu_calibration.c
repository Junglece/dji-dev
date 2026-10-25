#include "imu_calibration.h"

#include <math.h>

static int ImuCalibration_FloatReasonable(float value, float limit)
{
    return ((value == value) && (fabsf(value) <= limit)) ? 1 : 0;
}

int ImuCalibration_Validate(const ImuCalibrationConfig_t *config)
{
    uint8_t row;
    uint8_t col;
    uint8_t column_nonzero[3] = { 0u, 0u, 0u };

    if (config == 0)
    {
        return 0;
    }
    for (row = 0u; row < 3u; ++row)
    {
        uint8_t row_nonzero = 0u;

        if ((ImuCalibration_FloatReasonable(config->gyro_bias_body_rad_s[row], 1.0f) == 0) ||
            (ImuCalibration_FloatReasonable(config->accel_bias_sensor_mps2[row], 5.0f) == 0) ||
            (config->accel_scale[row] < 0.5f) || (config->accel_scale[row] > 1.5f))
        {
            return 0;
        }
        for (col = 0u; col < 3u; ++col)
        {
            int8_t value = config->sensor_to_body[row][col];

            if ((value != 0) && (value != 1) && (value != -1))
            {
                return 0;
            }
            if (value != 0)
            {
                row_nonzero += 1u;
                column_nonzero[col] += 1u;
            }
        }
        if (row_nonzero != 1u)
        {
            return 0;
        }
    }
    return ((column_nonzero[0] == 1u) && (column_nonzero[1] == 1u) &&
            (column_nonzero[2] == 1u)) ? 1 : 0;
}

void ImuCalibration_MapSensorToBody(const ImuCalibrationConfig_t *config,
                                    const float sensor[3], float body[3])
{
    uint8_t row;
    uint8_t col;

    if ((config == 0) || (sensor == 0) || (body == 0))
    {
        return;
    }
    for (row = 0u; row < 3u; ++row)
    {
        float value = 0.0f;

        for (col = 0u; col < 3u; ++col)
        {
            value += (float)config->sensor_to_body[row][col] * sensor[col];
        }
        body[row] = value;
    }
}

void ImuCalibration_ApplyGyro(const ImuCalibrationConfig_t *config,
                              const float sensor_rad_s[3], float body_rad_s[3])
{
    uint8_t axis;

    if ((config == 0) || (sensor_rad_s == 0) || (body_rad_s == 0))
    {
        return;
    }
    ImuCalibration_MapSensorToBody(config, sensor_rad_s, body_rad_s);
    for (axis = 0u; axis < 3u; ++axis)
    {
        body_rad_s[axis] -= config->gyro_bias_body_rad_s[axis];
    }
}

void ImuCalibration_ApplyAccel(const ImuCalibrationConfig_t *config,
                               const float sensor_mps2[3], float body_mps2[3])
{
    float   calibrated_sensor[3];
    uint8_t axis;

    if ((config == 0) || (sensor_mps2 == 0) || (body_mps2 == 0))
    {
        return;
    }
    for (axis = 0u; axis < 3u; ++axis)
    {
        calibrated_sensor[axis] =
            (sensor_mps2[axis] - config->accel_bias_sensor_mps2[axis]) * config->accel_scale[axis];
    }
    ImuCalibration_MapSensorToBody(config, calibrated_sensor, body_mps2);
}
