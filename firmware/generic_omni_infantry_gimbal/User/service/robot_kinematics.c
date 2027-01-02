/* 读取本车实际反馈，换算并发布角度；不参与闭环或CAN收发。 */
#include "robot_kinematics.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "gimbal_control.h"
#include "device/bmi088/bmi088.h"
#include <math.h>

#define ROBOT_PI 3.14159265359f
#define ROBOT_TWO_PI 6.28318530718f

/* ===== 本车安装参数 ===== */
const RobotKinematicsConfig_t ROBOT_KINEMATICS_CONFIG = {
    YAW_FORWARD_RAD, ROBOT_PITCH_HORIZONTAL_RAD,
    1.0f, ROBOT_PITCH_DIRECTION, YAW_IMU_DIRECTION
};
/* ===== 私有发布队列 ===== */
static StaticQueue_t s_robot_state_queue_control;
RobotState_t g_robot_state_latest;
static QueueHandle_t s_robot_state_queue;

/* 统一到[-pi,pi)，跨编码器零点时保持本车Pitch行程连续。 */
static float WrapSigned(float angle)
{
    angle = fmodf(angle, ROBOT_TWO_PI);
    if (angle >= ROBOT_PI) angle -= ROBOT_TWO_PI;
    if (angle < -ROBOT_PI) angle += ROBOT_TWO_PI;
    return angle;
}

/* 各来源独立有效；保留原始时间，重复计算不制造新样本。 */
void RobotKinematics_Calculate(const RobotKinematicsInput_t *input,
    const RobotKinematicsConfig_t *config, RobotState_t *out)
{
    RobotState_t result = {0};
    float angle;
    result.yaw_timestamp_us = input->yaw_timestamp_us;
    result.pitch_timestamp_us = input->pitch_timestamp_us;
    result.imu_timestamp_us = input->imu_timestamp_us;
    angle = config->yaw_direction * (input->yaw_encoder_rad - config->yaw_zero_rad);
    if ((input->valid_flags & ROBOT_STATE_YAW_JOINT_VALID) && isfinite(angle))
    {
        result.yaw_joint_rad = WrapSigned(angle);
        result.yaw_joint_speed_rad_s = config->yaw_direction * input->yaw_motor_speed_rad_s;
        result.valid_flags |= ROBOT_STATE_YAW_JOINT_VALID;
    }
    angle = config->pitch_direction * (input->pitch_encoder_rad - config->pitch_zero_rad);
    if ((input->valid_flags & ROBOT_STATE_PITCH_VALID) && isfinite(angle))
    {
        result.pitch_rad = WrapSigned(angle);
        result.valid_flags |= ROBOT_STATE_PITCH_VALID;
    }
    angle = config->heading_direction * input->imu_yaw_rad;
    if ((input->valid_flags & ROBOT_STATE_HEADING_VALID) && isfinite(angle))
    {
        result.yaw_heading_rad = WrapSigned(angle);
        result.valid_flags |= ROBOT_STATE_HEADING_VALID;
    }
    *out = result;
}

/* 建立私有姿态队列；不暴露句柄，不创建任务。 */
int RobotKinematics_Init(void)
{
    if (s_robot_state_queue) return 0;
    s_robot_state_queue = xQueueCreateStatic(1u, sizeof(g_robot_state_latest),
                                             (uint8_t *)&g_robot_state_latest, &s_robot_state_queue_control);
    if (!s_robot_state_queue) return 0;
    return 1;
}

/* 控制任务是唯一生产者，反馈读取失败不沿用未初始化的局部数据。 */
void RobotKinematics_Step(void)
{
    RobotKinematicsInput_t input = {0};
    RobotState_t output;
    DjiMotorStateData_t motor;
    ImuOutput_t imu;
    if (!s_robot_state_queue) return;
    if (GimbalControl_GetYawState(&motor))
    {
        input.yaw_encoder_rad = motor.motor_single_turn_rad;
        input.yaw_motor_speed_rad_s = motor.motor_speed_rad_s;
        input.yaw_timestamp_us = motor.rx_timestamp_us;
        input.valid_flags |= ROBOT_STATE_YAW_JOINT_VALID;
    }
    if (GimbalControl_GetPitchState(&motor))
    {
        input.pitch_encoder_rad = motor.motor_single_turn_rad;
        input.pitch_timestamp_us = motor.rx_timestamp_us;
        input.valid_flags |= ROBOT_STATE_PITCH_VALID;
    }
    if (Bmi088_GetOutput(&imu))
    {
        input.imu_yaw_rad = imu.euler_rad[2];
        input.imu_timestamp_us = imu.timestamp_us;
        if (imu.attitude_flags & 1u)
            input.valid_flags |= ROBOT_STATE_HEADING_VALID;
    }
    RobotKinematics_Calculate(&input, &ROBOT_KINEMATICS_CONFIG, &output);
    (void)xQueueOverwrite(s_robot_state_queue, &output);
}

/* 多个消费者读取各自副本，不取走结果。 */
int RobotKinematics_GetOutput(RobotState_t *out)
{
    return s_robot_state_queue && out && xQueuePeek(s_robot_state_queue, out, 0u) == pdPASS;
}
