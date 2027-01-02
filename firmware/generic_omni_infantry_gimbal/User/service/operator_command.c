/* 操作来源、通道映射和归一化集中在这里；不运行运动控制或CAN编码。 */
#include "operator_command.h"
#include "system_timebase_1mhz.h"
#include "gimbal_control.h"
#include "device/dbus/dbus.h"
#include "FreeRTOS.h"
#include "queue.h"
#include <math.h>

#define OPERATOR_DEADBAND 20
#define OPERATOR_MAX_VELOCITY_MM_S 3750.0f /* 底盘既有0.8增益后为3m/s。 */
#define OPERATOR_MAX_WZ_MRAD_S 12566.0f
#define OPERATOR_YAW_DIRECTION (-1.0f)
#define OPERATOR_PITCH_DIRECTION (-1.0f)
#define OPERATOR_PITCH_RATE_RAD_S 5.0f
#define OPERATOR_VX_DIRECTION 1.0f
#define OPERATOR_VY_DIRECTION (-1.0f)
#define OPERATOR_WZ_DIRECTION 1.0f

static StaticQueue_t s_operator_queue_control;
OperatorCommand_t g_operator_latest;
static QueueHandle_t s_operator_queue;

/* 扣除中心死区，保留正负号；调用处按对应物理范围换算。 */
static float StickValue(int16_t value)
{
    if (value > OPERATOR_DEADBAND) return (float)(value - OPERATOR_DEADBAND);
    if (value < -OPERATOR_DEADBAND) return (float)(value + OPERATOR_DEADBAND);
    return 0.0f;
}

/* 静态内存全部有效，长度和项大小固定。 */
void OperatorCommand_Init(void)
{
    s_operator_queue = xQueueCreateStatic(1u, sizeof(g_operator_latest),
                                          (uint8_t *)&g_operator_latest, &s_operator_queue_control);
}

/* 遥控失联时发布 STOP 和 OFF。在线时左右拨杆独立，右拨杆 STOP 不会清除左拨杆请求。 */
void OperatorCommand_Step(uint32_t now_us)
{
    static SampleAge_t remote;
    DbusOutput_t input;
    OperatorCommand_t command = {0};
    const float span = (float)(DBUS_CHANNEL_RANGE - OPERATOR_DEADBAND);
    if (Dbus_GetOutput(&input))
    {
        command.timestamp_us = input.timestamp_us;
        command.remote_online = (uint8_t)SampleAge_IsFresh(&remote, input.sequence,
            now_us - input.timestamp_us, DBUS_INPUT_TIMEOUT_US);
        if (command.remote_online)
        {
            if (input.switch_left == DBUS_SWITCH_MIDDLE)
                command.shooter = OPERATOR_SHOOTER_SPIN;
            else if (input.switch_left == DBUS_SWITCH_UP)
                command.shooter = OPERATOR_SHOOTER_FEED;
        }
        if (command.remote_online &&
            (input.switch_right == DBUS_SWITCH_UP || input.switch_right == DBUS_SWITCH_MIDDLE))
        {
            float length_squared;
            command.mode = input.switch_right == DBUS_SWITCH_UP ? OPERATOR_FREE :
                           (StickValue(input.wheel) != 0.0f ? OPERATOR_SPIN : OPERATOR_FOLLOW);
            command.yaw_rate_rad_s = OPERATOR_YAW_DIRECTION * YAW_MAX_SPEED_RAD_S *
                                     StickValue(input.channel[0]) / span;
            command.pitch_rate_rad_s = StickValue(input.channel[1]) *
                (OPERATOR_PITCH_DIRECTION * OPERATOR_PITCH_RATE_RAD_S / span);
            command.vx_mm_s = StickValue(input.channel[3]) / span * OPERATOR_VX_DIRECTION;
            command.vy_mm_s = StickValue(input.channel[2]) / span * OPERATOR_VY_DIRECTION;
            length_squared = command.vx_mm_s * command.vx_mm_s + command.vy_mm_s * command.vy_mm_s;
            if (length_squared > 1.0f)
            {
                float scale = 1.0f / sqrtf(length_squared);
                command.vx_mm_s *= scale;
                command.vy_mm_s *= scale;
            }
            command.vx_mm_s *= OPERATOR_MAX_VELOCITY_MM_S;
            command.vy_mm_s *= OPERATOR_MAX_VELOCITY_MM_S;
            command.wz_mrad_s = StickValue(input.wheel) / span *
                                OPERATOR_WZ_DIRECTION * OPERATOR_MAX_WZ_MRAD_S;
        }
    }
    (void)xQueueOverwrite(s_operator_queue, &command);
}

/* 操作指令的唯一读取出口。 */
int OperatorCommand_GetOutput(OperatorCommand_t *out)
{
    return s_operator_queue && out && xQueuePeek(s_operator_queue, out, 0u) == pdPASS;
}
