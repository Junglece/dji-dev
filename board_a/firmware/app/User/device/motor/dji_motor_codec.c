#include "dji_motor_codec.h"

/* 大端读写是本模块唯一的"技巧"，集中在这三个函数里，别处不许自己移位。 */

static void DjiMotor_PutI16Be(uint8_t *out, int16_t value)
{
    uint16_t raw = (uint16_t)value;

    out[0] = (uint8_t)((raw >> 8) & 0xFFu);
    out[1] = (uint8_t)(raw & 0xFFu);
}

static int16_t DjiMotor_GetI16Be(const uint8_t *in)
{
    return (int16_t)(((uint16_t)in[0] << 8) | (uint16_t)in[1]);
}

static uint16_t DjiMotor_GetU16Be(const uint8_t *in)
{
    return (uint16_t)(((uint16_t)in[0] << 8) | (uint16_t)in[1]);
}

void DjiMotor_PackControlFrame(uint8_t out[8], const int16_t current_raw[4])
{
    uint8_t index;

    if ((out == 0) || (current_raw == 0))
    {
        return;
    }
    for (index = 0u; index < 4u; ++index)
    {
        int16_t value = current_raw[index];

        /* 先钳位再打包：负数的钳位下限最容易写错（-32768 取反会溢出），所以两头都判。 */
        if (value > (int16_t)DJI_MOTOR_CURRENT_RAW_MAX)
        {
            value = (int16_t)DJI_MOTOR_CURRENT_RAW_MAX;
        }
        if (value < (int16_t)DJI_MOTOR_CURRENT_RAW_MIN)
        {
            value = (int16_t)DJI_MOTOR_CURRENT_RAW_MIN;
        }
        DjiMotor_PutI16Be(&out[index * 2u], value);
    }
}

void DjiMotor_UnpackFeedback(const uint8_t in[8], DjiMotorFeedbackRaw_t *out)
{
    if ((in == 0) || (out == 0))
    {
        return;
    }
    out->angle_counts  = DjiMotor_GetU16Be(&in[0]);
    out->speed_rpm     = DjiMotor_GetI16Be(&in[2]);
    out->current_raw   = DjiMotor_GetI16Be(&in[4]);
    out->temperature_c = in[6];
    out->reserved      = in[7];
}

uint32_t DjiMotor_ControlFrameId(uint8_t motor_id)
{
    if ((motor_id >= 1u) && (motor_id <= 4u))
    {
        return DJI_MOTOR_CONTROL_ID_LOW;
    }
    if ((motor_id >= 5u) && (motor_id <= 8u))
    {
        return DJI_MOTOR_CONTROL_ID_HIGH;
    }
    return 0u;
}

uint32_t DjiMotor_FeedbackFrameId(uint8_t motor_id)
{
    if ((motor_id >= 1u) && (motor_id <= 8u))
    {
        return (uint32_t)DJI_MOTOR_FEEDBACK_ID_BASE + (uint32_t)motor_id;
    }
    return 0u;
}
