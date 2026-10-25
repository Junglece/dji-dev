/* yaw始终惯性自稳，中档底盘追随云台；pitch保持机械双环。 */
#include "gimbal_control.h"
#include "gimbal_control_config.h"
#include "system_timebase_1mhz.h"
#include "device/dbus/dbus.h"
#include "device/bmi088/bmi088.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

#define YAW_TWO_PI 6.28318530718f

static DjiMotor_t s_yaw, s_pitch;
static DjiMotor_t *const s_transmit_motors[] = {&s_yaw, &s_pitch};
static GimbalControlStatus_t s_status;
static GimbalYawControl_t s_control;
static GimbalPid_t s_speed_pid, s_position_pid;
static int s_initialized;
static uint8_t s_pitch_tracking;
static float s_pitch_target_rad; /* 行程内用-30..10度表达，避免0度处限位跳变 */

static float s_follow_kp = YAW_FOLLOW_KP_DEFAULT;
static float s_follow_kd = YAW_FOLLOW_KD_DEFAULT;

/* 修改底盘追随P，不改yaw电机PID。 */
int GimbalControl_SetFollowKp(float value)
{
    if (!(value >= 0.0f && value <= YAW_FOLLOW_KP_MAX)) return 0;
    taskENTER_CRITICAL();
    s_follow_kp = value;
    taskEXIT_CRITICAL();
    return 1;
}

/* 复制当前底盘追随P。 */
float GimbalControl_GetFollowKp(void)
{
    float value;
    taskENTER_CRITICAL();
    value = s_follow_kp;
    taskEXIT_CRITICAL();
    return value;
}

/* 修改底盘追随D；有符号相对角速度直接作误差导数，不差分编码器。 */
int GimbalControl_SetFollowKd(float value)
{
    if (!(value >= 0.0f && value <= YAW_FOLLOW_KD_MAX)) return 0;
    taskENTER_CRITICAL();
    s_follow_kd = value;
    taskEXIT_CRITICAL();
    return 1;
}

/* 复制当前底盘追随D。 */
float GimbalControl_GetFollowKd(void)
{
    float value;
    taskENTER_CRITICAL();
    value = s_follow_kd;
    taskEXIT_CRITICAL();
    return value;
}

/* APP集中绑定两台实例和完整CAN命令组，不在初始化时发出运动命令。 */
int GimbalControl_Init(void)
{
    s_control.speed_pid = YAW_SPEED_PID_CONFIG;
    s_control.position_pid = YAW_POSITION_PID_CONFIG;
    GimbalPid_Reset(&s_speed_pid);
    GimbalPid_Reset(&s_position_pid);
    s_initialized = GimbalPid_IsConfigValid(&s_control.speed_pid, GIMBAL_SPEED_PID) &&
                    GimbalPid_IsConfigValid(&s_control.position_pid, GIMBAL_POSITION_PID) &&
                    DjiMotor_Init(&s_yaw, &YAW_MOTOR_CONFIG) &&
                    DjiMotor_Init(&s_pitch, &PITCH_MOTOR_CONFIG) &&
                    DjiMotor_ConfigureCanGroups(s_transmit_motors, 2u);
    return s_initialized;
}

/* 死区外线性归一化为航向目标变化速度；回中不再改变位置目标。 */
static float GimbalControl_StickSpeed(int16_t stick)
{
    if (stick > YAW_STICK_DEADBAND)
        return YAW_REMOTE_DIRECTION * YAW_MAX_SPEED_RAD_S * (float)(stick - YAW_STICK_DEADBAND) /
               (float)(DBUS_CHANNEL_RANGE - YAW_STICK_DEADBAND);
    if (stick < -YAW_STICK_DEADBAND)
        return YAW_REMOTE_DIRECTION * YAW_MAX_SPEED_RAD_S * (float)(stick + YAW_STICK_DEADBAND) /
               (float)(DBUS_CHANNEL_RANGE - YAW_STICK_DEADBAND);
    return 0.0f;
}

/* 目标只在测得的40度行程内变化；最高/最低不是按原始数值大小排序。 */
static float PitchControl_LimitTarget(float angle)
{
    if (angle < PITCH_HIGHEST_RAD) return PITCH_HIGHEST_RAD;
    if (angle > PITCH_LOWEST_RAD) return PITCH_LOWEST_RAD;
    return angle;
}

/* 右竖杆改变位置目标的速度，回中保持；首次运行从当前绝对角开始。 */
static void PitchControl_Step(const DbusOutput_t *input, uint32_t now_us, uint32_t dt_us,
                              int output_enabled)
{
    DjiMotorStateData_t state;
    int running = output_enabled && input &&
                  (input->switch_right == DBUS_SWITCH_UP || input->switch_right == DBUS_SWITCH_MIDDLE) &&
                  DjiMotor_GetState(&s_pitch, &state) &&
                  (uint32_t)(SystemTimebase_NowUs() - state.rx_timestamp_us) < DJI_MOTOR_FEEDBACK_TIMEOUT_US;
    if (running)
    {
        int16_t stick = input->channel[1];
        float rate = 0.0f;
        float absolute_target;
        if (!s_pitch_tracking)
        {
            float angle = state.motor_single_turn_rad;
            if (angle > 3.14159265359f) angle -= 6.28318530718f;
            s_pitch_target_rad = PitchControl_LimitTarget(angle);
            s_pitch_tracking = 1u;
        }
        if (stick > PITCH_STICK_DEADBAND)
            rate = (float)(stick - PITCH_STICK_DEADBAND);
        else if (stick < -PITCH_STICK_DEADBAND)
            rate = (float)(stick + PITCH_STICK_DEADBAND);
        rate *= PITCH_REMOTE_DIRECTION * PITCH_TARGET_RATE_RAD_S /
                (float)(DBUS_CHANNEL_RANGE - PITCH_STICK_DEADBAND);
        s_pitch_target_rad = PitchControl_LimitTarget(s_pitch_target_rad + rate * ((float)dt_us * 1e-6f));
        absolute_target = s_pitch_target_rad < 0.0f ? s_pitch_target_rad + 6.28318530718f : s_pitch_target_rad;
        (void)DjiMotor_SetPosition(&s_pitch, absolute_target);
    }
    else
    {
        s_pitch_tracking = 0u;
        DjiMotor_Stop(&s_pitch);
    }
    DjiMotor_ControlStep(&s_pitch, now_us, dt_us, output_enabled);
}

/* 归一化圆周角，目标跨0与反馈跨正负pi时仍走最短误差。 */
static float GimbalControl_WrapAngle(float angle)
{
    angle = fmodf(angle, YAW_TWO_PI);
    return angle < 0.0f ? angle + YAW_TWO_PI : angle;
}

/* 有符号最短圆周差(-pi,pi]，用于目标超前限幅判据。 */
static float GimbalControl_WrapSigned(float angle)
{
    angle = fmodf(angle, YAW_TWO_PI);
    if (angle > 3.14159265359f) angle -= YAW_TWO_PI;
    if (angle < -3.14159265359f) angle += YAW_TWO_PI;
    return angle;
}

/* APP唯一目标所有者：yaw用IMU双环，pitch仍用编码器双环；失联/停止即STOP。 */
void GimbalControl_Step(uint32_t now_us, uint32_t dt_us, int output_enabled)
{
    DbusOutput_t input;
    ImuOutput_t imu;
    DjiMotorStateData_t yaw_state;
    GimbalYawControl_t control;
    float measured_position, measured_speed, effort;
    GimbalControlStatus_t status = s_status;
    if (!s_initialized) return; /* 初始化失败不控制，也不在周期内重试。 */
    (void)GimbalControl_GetYawControl(&control);
    control.speed_reference_rad_s = 0.0f;
    (void)DjiMotor_UpdateFeedback(&s_yaw);
    (void)DjiMotor_UpdateFeedback(&s_pitch);
    status.remote_online = (uint8_t)(Dbus_GetOutput(&input) &&
                           (uint32_t)(SystemTimebase_NowUs() - input.timestamp_us) < DBUS_INPUT_TIMEOUT_US);
    status.mode = GIMBAL_CONTROL_STOP;
    status.chassis_wz_rad_s = 0.0f;
    if (status.remote_online && output_enabled &&
        (input.switch_right == DBUS_SWITCH_UP || input.switch_right == DBUS_SWITCH_MIDDLE) &&
        Bmi088_GetOutput(&imu) && (imu.attitude_flags & 1u) &&
        (uint32_t)(SystemTimebase_NowUs() - imu.timestamp_us) < YAW_IMU_TIMEOUT_US &&
        isfinite(imu.euler_rad[2]) &&
        isfinite(imu.gyro_body_rad_s[2]) &&
        DjiMotor_GetState(&s_yaw, &yaw_state) &&
        (uint32_t)(SystemTimebase_NowUs() - yaw_state.rx_timestamp_us) < DJI_MOTOR_FEEDBACK_TIMEOUT_US)
    {
        measured_position = GimbalControl_WrapAngle(YAW_IMU_DIRECTION * imu.euler_rad[2]);
        measured_speed = YAW_IMU_DIRECTION * imu.gyro_body_rad_s[2];
        if (s_status.mode == GIMBAL_CONTROL_STOP)
        {
            control.heading_target_rad = measured_position; /* 重新启用从当前朝向开始，不追旧目标。 */
        }
        control.heading_target_rad = GimbalControl_WrapAngle(control.heading_target_rad +
            GimbalControl_StickSpeed(input.channel[0]) * ((float)dt_us * 1e-6f));
        /* 限制目标相对实测航向的超前量，避免位置误差跨越±pi换号；受阻时不无限积累目标。 */
        {
            float lead = GimbalControl_WrapSigned(control.heading_target_rad - measured_position);
            if (lead > YAW_TARGET_LEAD_MAX_RAD)
                control.heading_target_rad = GimbalControl_WrapAngle(measured_position + YAW_TARGET_LEAD_MAX_RAD);
            else if (lead < -YAW_TARGET_LEAD_MAX_RAD)
                control.heading_target_rad = GimbalControl_WrapAngle(measured_position - YAW_TARGET_LEAD_MAX_RAD);
        }
        /* IMU航向 -> 惯性角速度参考 -> effort；编码器速度不进入这两个环。 */
        if (dt_us != 0u)
        {
            float dt_s = (float)dt_us * 0.000001f;
            control.speed_reference_rad_s = GimbalPid_Step(&s_position_pid, &control.position_pid,
                control.heading_target_rad, measured_position, dt_s, YAW_MAX_SPEED_RAD_S, YAW_TWO_PI);
            effort = GimbalPid_Step(&s_speed_pid, &control.speed_pid, control.speed_reference_rad_s,
                measured_speed, dt_s, 1.0f, 0.0f);
            if (!isfinite(effort))
            {
                effort = 0.0f;
                GimbalPid_Reset(&s_speed_pid);
                GimbalPid_Reset(&s_position_pid);
            }
            (void)DjiMotor_SetEffort(&s_yaw, effort);
        }
        else
        {
            GimbalPid_Reset(&s_speed_pid);
            GimbalPid_Reset(&s_position_pid);
            DjiMotor_Stop(&s_yaw);
        }
        status.mode = GIMBAL_CONTROL_FREE;
        if (input.switch_right == DBUS_SWITCH_MIDDLE)
        {
            if (input.wheel > YAW_STICK_DEADBAND || input.wheel < -YAW_STICK_DEADBAND)
                status.mode = GIMBAL_CONTROL_SPIN;
            else
            {
                float error = GimbalControl_WrapSigned(yaw_state.motor_single_turn_rad - YAW_FORWARD_RAD);
                float wz = GimbalControl_GetFollowKd() * yaw_state.motor_speed_rad_s;
                status.mode = GIMBAL_CONTROL_FOLLOW;
                /* error'=关节相对角速度；追近时为负，D减速。P有死区，D在区内仍阻尼。 */
                if (fabsf(error) > YAW_FOLLOW_DEADBAND_RAD)
                    wz += GimbalControl_GetFollowKp() * error;
                wz *= YAW_CHASSIS_DIRECTION;
                if (wz > YAW_FOLLOW_MAX_RAD_S) wz = YAW_FOLLOW_MAX_RAD_S;
                if (wz < -YAW_FOLLOW_MAX_RAD_S) wz = -YAW_FOLLOW_MAX_RAD_S;
                status.chassis_wz_rad_s = wz;
            }
        }
    }
    else
    {
        GimbalPid_Reset(&s_speed_pid);
        GimbalPid_Reset(&s_position_pid);
        DjiMotor_Stop(&s_yaw);
    }
    DjiMotor_ControlStep(&s_yaw, now_us, dt_us, output_enabled);
    PitchControl_Step(status.remote_online && output_enabled ? &input : 0, now_us, dt_us, output_enabled);
    taskENTER_CRITICAL();
    s_status = status;
    s_control.heading_target_rad = control.heading_target_rad;
    s_control.speed_reference_rad_s = control.speed_reference_rad_s;
    taskEXIT_CRITICAL();
}

/* 复制APP惯性目标、速度参考与活动增益，不读取电机的effort请求。 */
int GimbalControl_GetYawControl(GimbalYawControl_t *out)
{
    if (!s_initialized || !out) return 0;
    taskENTER_CRITICAL();
    *out = s_control;
    taskEXIT_CRITICAL();
    return 1;
}
/* 复制yaw反馈，不更新采样时间或执行解析。 */
int GimbalControl_GetYawState(DjiMotorStateData_t *out)
{
    return s_initialized && DjiMotor_GetState(&s_yaw, out);
}
/* 复制yaw控制结果，不运行PID或发送命令。 */
int GimbalControl_GetYawOutput(DjiMotorOutputData_t *out)
{
    return s_initialized && DjiMotor_GetOutput(&s_yaw, out);
}
/* 复制pitch反馈；不暴露应用持有的电机实例。 */
int GimbalControl_GetPitchState(DjiMotorStateData_t *out)
{
    return s_initialized && DjiMotor_GetState(&s_pitch, out);
}
/* 复制pitch绝对位置请求供遥测使用，不设置目标。 */
int GimbalControl_GetPitchControl(DjiMotorControlData_t *out)
{
    return s_initialized && DjiMotor_GetControl(&s_pitch, out);
}
/* 复制外环产生的内环速度目标及本拍输出，供遥测读取。 */
int GimbalControl_GetPitchOutput(DjiMotorOutputData_t *out)
{
    return s_initialized && DjiMotor_GetOutput(&s_pitch, out);
}
/* Host RX与控制任务之间复制小状态。 */
void GimbalControl_GetStatus(GimbalControlStatus_t *out)
{
    if (out == 0) return;
    taskENTER_CRITICAL();
    *out = s_status;
    taskEXIT_CRITICAL();
}
/* 主机修改APP惯性环的一项增益；不访问电机PID，也不重置计算历史。 */
int GimbalControl_SetYawPidParameter(GimbalPidLoop_e loop, GimbalPidParameter_e field, float value)
{
    GimbalPidConfig_t pid;
    int accepted;
    if (!s_initialized || (unsigned)loop > GIMBAL_POSITION_PID) return 0;
    taskENTER_CRITICAL();
    pid = loop == GIMBAL_SPEED_PID ? s_control.speed_pid : s_control.position_pid;
    switch (field)
    {
    case GIMBAL_PID_KP: pid.kp = value; break;
    case GIMBAL_PID_KI: pid.ki = value; break;
    case GIMBAL_PID_KD: pid.kd = value; break;
    case GIMBAL_PID_FILTER_TIME: pid.derivative_tau_s = value; break;
    default:
        taskEXIT_CRITICAL();
        return 0;
    }
    accepted = GimbalPid_IsConfigValid(&pid, loop);
    if (accepted)
    {
        if (loop == GIMBAL_SPEED_PID) s_control.speed_pid = pid;
        else s_control.position_pid = pid;
    }
    taskEXIT_CRITICAL();
    return accepted;
}
/* 主机只改指定Kp；完整PID候选仍由电机库校验并发布。 */
int GimbalControl_SetPitchKp(DjiMotorPidLoop_e loop, float value)
{
    DjiMotorControlData_t control;
    DjiMotorPidConfig_t pid;
    int accepted = 0;
    if (!s_initialized || (unsigned)loop > DJI_MOTOR_POSITION_PID) return 0;
    taskENTER_CRITICAL();
    if (DjiMotor_GetControl(&s_pitch, &control))
    {
        pid = loop == DJI_MOTOR_SPEED_PID ? control.speed_pid : control.position_pid;
        pid.kp = value;
        accepted = DjiMotor_SetPid(&s_pitch, loop, &pid);
    }
    taskEXIT_CRITICAL();
    return accepted;
}
