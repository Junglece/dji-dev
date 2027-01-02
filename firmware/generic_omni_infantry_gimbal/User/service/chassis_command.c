/* 底盘操作的完整计算：坐标旋转、人工旋转、跟随PD和最终命令。 */
#include "chassis_command.h"
#include "system_timebase_1mhz.h"
#include "robot_kinematics.h"
#include "gimbal_control.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

#define CHASSIS_FOLLOW_MAX_RAD_S 6.0f
#define CHASSIS_FOLLOW_DEADBAND_RAD 0.034906585f
#define CHASSIS_FOLLOW_DIRECTION 1.0f

static float s_follow_kp = CHASSIS_FOLLOW_KP_DEFAULT;
static float s_follow_kd = CHASSIS_FOLLOW_KD_DEFAULT;
ChassisCommand_t g_chassis_command_latest;

/* 保留原自由/跟随/小陀螺行为；末端只做已有物理范围内的整数化。 */
void ChassisCommand_Step(int output_enabled)
{
    OperatorCommand_t input;
    RobotState_t state;
    ChassisCommand_t command = {0};
    /* 各档均用新鲜的 Yaw 关节角旋转平移向量。中档还要求 Yaw 惯性控制有效。 */
    if (OperatorCommand_GetOutput(&input) && input.mode != OPERATOR_STOP && output_enabled &&
        RobotKinematics_GetOutput(&state) && (state.valid_flags & ROBOT_STATE_YAW_JOINT_VALID) &&
        (uint32_t)(SystemTimebase_NowUs() - state.yaw_timestamp_us) < DJI_MOTOR_FEEDBACK_TIMEOUT_US &&
        (input.mode == OPERATOR_FREE || GimbalControl_IsRunning()))
    {
        float delta = state.yaw_joint_rad;
        command.mode = input.mode;
        command.enabled = 1u;
        command.joint_mrad = (int16_t)(delta * 1000.0f);
        command.vx_mm_s = (int16_t)(input.vx_mm_s * cosf(delta) - input.vy_mm_s * sinf(delta));
        command.vy_mm_s = (int16_t)(input.vx_mm_s * sinf(delta) + input.vy_mm_s * cosf(delta));
        command.wz_mrad_s = (int16_t)input.wz_mrad_s;
        if (input.mode == OPERATOR_FOLLOW)
        {
            float wz = ChassisCommand_GetFollowKd() * state.yaw_joint_speed_rad_s;
            if (fabsf(delta) > CHASSIS_FOLLOW_DEADBAND_RAD)
                wz += ChassisCommand_GetFollowKp() * delta;
            wz *= CHASSIS_FOLLOW_DIRECTION;
            if (wz > CHASSIS_FOLLOW_MAX_RAD_S) wz = CHASSIS_FOLLOW_MAX_RAD_S;
            if (wz < -CHASSIS_FOLLOW_MAX_RAD_S) wz = -CHASSIS_FOLLOW_MAX_RAD_S;
            command.wz_mrad_s = (int16_t)(wz * 1000.0f);
        }
    }
    taskENTER_CRITICAL();
    g_chassis_command_latest = command;
    taskEXIT_CRITICAL();
}

/* Host与通信只读取结果，不触发计算。 */
void ChassisCommand_GetOutput(ChassisCommand_t *out)
{
    taskENTER_CRITICAL();
    *out = g_chassis_command_latest;
    taskEXIT_CRITICAL();
}

/* 两个参数各自保存一份，NaN及越界候选不写入。 */
int ChassisCommand_SetFollowKp(float value)
{
    if (!(value >= 0.0f && value <= CHASSIS_FOLLOW_KP_MAX)) return 0;
    taskENTER_CRITICAL();
    s_follow_kp = value;
    taskEXIT_CRITICAL();
    return 1;
}

/* 修改跟随阻尼；不改变云台IMU内外环。 */
int ChassisCommand_SetFollowKd(float value)
{
    if (!(value >= 0.0f && value <= CHASSIS_FOLLOW_KD_MAX)) return 0;
    taskENTER_CRITICAL();
    s_follow_kd = value;
    taskEXIT_CRITICAL();
    return 1;
}

/* 复制当前P参数。 */
float ChassisCommand_GetFollowKp(void)
{
    float value;
    taskENTER_CRITICAL();
    value = s_follow_kp;
    taskEXIT_CRITICAL();
    return value;
}

/* 复制当前D参数。 */
float ChassisCommand_GetFollowKd(void)
{
    float value;
    taskENTER_CRITICAL();
    value = s_follow_kd;
    taskEXIT_CRITICAL();
    return value;
}
