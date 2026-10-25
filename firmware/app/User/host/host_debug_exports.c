/* 本APP的变量导出目录和只读取样/所有者写入适配。 */
#include "host_debug_exports.h"
#include "host_debug.h"
#include "device/bmi088/bmi088.h"
#include "device/dbus/dbus.h"
#include "system_timebase_1mhz.h"

#define RAD_TO_DEG 57.2957795131f

/* 种子只观测已有输入，不包含电机实例、目标或整机调参入口。 */
enum
{
    IDX_GYRO_X, IDX_GYRO_Y, IDX_GYRO_Z,
    IDX_ACCEL_X, IDX_ACCEL_Y, IDX_ACCEL_Z,
    IDX_ROLL, IDX_PITCH, IDX_YAW, IDX_TEMPERATURE,
    IDX_CH0, IDX_CH1, IDX_CH2, IDX_CH3, IDX_WHEEL, IDX_SWITCH_RIGHT, IDX_SWITCH_LEFT,
    IDX_COUNT
};

static const HostDebugExport_t s_exports[IDX_COUNT] =
{
    {{0x0231u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "imu.gyro_sensor_x", "rad/s"}, 0},
    {{0x0232u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "imu.gyro_sensor_y", "rad/s"}, 0},
    {{0x0233u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "imu.gyro_sensor_z", "rad/s"}, 0},
    {{0x0241u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "imu.accel_sensor_x", "m/s2"}, 0},
    {{0x0242u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "imu.accel_sensor_y", "m/s2"}, 0},
    {{0x0243u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "imu.accel_sensor_z", "m/s2"}, 0},
    {{0x0261u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "imu.roll", "deg"}, 0},
    {{0x0262u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "imu.pitch", "deg"}, 0},
    {{0x0263u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "imu.yaw", "deg"}, 0},
    {{0x0251u, PROTO_DEBUG_F32, 0u, 0u, 0u, 0u, "imu.temperature", "C"}, 0},
    {{0x0301u, PROTO_DEBUG_I32, 0u, 0u, 0u, 0u, "remote.ch0", "count"}, 0},
    {{0x0302u, PROTO_DEBUG_I32, 0u, 0u, 0u, 0u, "remote.ch1", "count"}, 0},
    {{0x0303u, PROTO_DEBUG_I32, 0u, 0u, 0u, 0u, "remote.ch2", "count"}, 0},
    {{0x0304u, PROTO_DEBUG_I32, 0u, 0u, 0u, 0u, "remote.ch3", "count"}, 0},
    {{0x0305u, PROTO_DEBUG_I32, 0u, 0u, 0u, 0u, "remote.wheel", "count"}, 0},
    {{0x0306u, PROTO_DEBUG_U32, 0u, 0u, 0u, 0u, "remote.switch_right", "1"}, 0},
    {{0x0307u, PROTO_DEBUG_U32, 0u, 0u, 0u, 0u, "remote.switch_left", "1"}, 0}
};

/* 只为有限浮点观测置有效位。 */
static void CaptureFloat(uint32_t *bits, uint64_t *valid, uint8_t index, float value)
{
    bits[index] = ProtoDebug_FloatBits(value);
    if ((bits[index] & 0x7F800000u) != 0x7F800000u)
        *valid |= (uint64_t)1u << index;
}

/* 每个设备只读一份完整副本；读取失败不延长原数据的有效期。 */
static uint64_t HostDebugExports_Capture(uint32_t now_us, uint32_t *bits)
{
    ImuOutput_t imu;
    DbusOutput_t remote;
    uint64_t valid = 0u;
    uint8_t i;
    (void)now_us;
    memset(bits, 0, sizeof(uint32_t) * IDX_COUNT);
    if (Bmi088_GetOutput(&imu) && (uint32_t)(SystemTimebase_NowUs() - imu.timestamp_us) < 10000u)
    {
        for (i = 0u; i < 3u; ++i)
        {
            CaptureFloat(bits, &valid, (uint8_t)(IDX_GYRO_X + i), imu.gyro_sensor_rad_s[i]);
            CaptureFloat(bits, &valid, (uint8_t)(IDX_ACCEL_X + i), imu.accel_sensor_mps2[i]);
            if (imu.attitude_flags & 1u)
                CaptureFloat(bits, &valid, (uint8_t)(IDX_ROLL + i), imu.euler_rad[i] * RAD_TO_DEG);
        }
        CaptureFloat(bits, &valid, IDX_TEMPERATURE, imu.temperature_c);
    }
    if (Dbus_GetOutput(&remote) && (uint32_t)(SystemTimebase_NowUs() - remote.timestamp_us) < DBUS_INPUT_TIMEOUT_US)
    {
        for (i = 0u; i < 4u; ++i)
            bits[IDX_CH0 + i] = (uint32_t)(int32_t)remote.channel[i];
        bits[IDX_WHEEL] = (uint32_t)(int32_t)remote.wheel;
        bits[IDX_SWITCH_RIGHT] = remote.switch_right;
        bits[IDX_SWITCH_LEFT] = remote.switch_left;
        valid |= ((uint64_t)0x7Fu << IDX_CH0);
    }
    return valid;
}

/* 注入种子只读目录，不授予执行器输出或保存Flash。 */
int HostDebugExports_Init(void)
{
    return HostDebug_Init(s_exports, IDX_COUNT, HostDebugExports_Capture);
}
